"""PhysX contact-event tracking and bilateral grasp validation."""

from typing import Any

from pxr import PhysicsSchemaTools, Usd


class PhysicalContactTracker:
    """Track recent chip/fingertip contacts reported by the PhysX solver."""

    def __init__(
        self,
        object_prim: Usd.Prim,
        robot_root_path: str,
        closing_rotation: tuple[tuple[float, float, float], ...],
    ) -> None:
        """Initialize contact history for one manipulated object.

        Args:
            object_prim: Dynamic chip/housing prim.
            robot_root_path: Root path of the YuMi articulation.
            closing_rotation: Configured left TCP rotation matrix.

        Returns:
            None.
        """
        root = robot_root_path.rstrip("/")
        self.object_path = str(object_prim.GetPath())
        self.closing_axis = tuple(float(row[0]) for row in closing_rotation)
        self.finger_prefixes = {
            "l_l": f"{root}/gripper_l_finger_l",
            "l_r": f"{root}/gripper_l_finger_r",
            "r_l": f"{root}/gripper_r_finger_l",
            "r_r": f"{root}/gripper_r_finger_r",
        }
        self.evidence: dict[str, dict[str, Any]] = {}
        self.diagnostics: dict[str, dict[str, Any]] = {}
        self.left_arm_obstructions: dict[str, dict[str, Any]] = {}
        self.all_contact_pairs: dict[str, dict[str, Any]] = {}
        self.callback_count = 0
        self.frame = 0

    def current_robot_self_contacts(
        self,
        maximum_age_frames: int = 3,
        minimum_impulse_ns: float = 0.02,
    ) -> dict[str, dict[str, Any]]:
        """Return recent contacts between distinct YuMi rigid links.

        Adjacent links are allowed to meet at their shared joint.  Every
        other robot/robot pair is a collision, including an arm link against
        the base or torso.  This is deliberately evaluated from PhysX contact
        reports rather than only from sparse kinematic link origins.
        """
        root = self.finger_prefixes["l_l"].split("/gripper_", 1)[0]
        chain = {
            frozenset((f"yumi_link_{index}_l", f"yumi_link_{index + 1}_l"))
            for index in range(1, 7)
        } | {
            frozenset((f"yumi_link_{index}_r", f"yumi_link_{index + 1}_r"))
            for index in range(1, 7)
        }
        chain |= {
            frozenset(("yumi_link_7_l", "gripper_l_base")),
            frozenset(("yumi_link_7_r", "gripper_r_base")),
            frozenset(("gripper_l_base", "gripper_l_finger_l")),
            frozenset(("gripper_l_base", "gripper_l_finger_r")),
            frozenset(("gripper_r_base", "gripper_r_finger_l")),
            frozenset(("gripper_r_base", "gripper_r_finger_r")),
        }
        collisions = {}
        for key, observation in self.all_contact_pairs.items():
            if self.frame - int(observation["last_update_frame"]) > maximum_age_frames:
                continue
            if float(observation["maximum_impulse_ns"]) < minimum_impulse_ns:
                continue
            links = set()
            for path in observation.get("paths", ()):
                if not path.startswith(root + "/"):
                    continue
                remainder = path[len(root) + 1 :]
                link = remainder.split("/", 1)[0]
                if link and link != "joints":
                    links.add(link)
            if len(links) < 2:
                continue
            if len(links) == 2 and frozenset(links) in chain:
                continue
            collisions[key] = observation
        return collisions

    def set_frame(self, frame: int) -> None:
        """Set the current executor frame used to age contact evidence.

        Args:
            frame: Monotonically increasing simulation update number.

        Returns:
            None.
        """
        self.frame = int(frame)

    def clear_left_contacts(self) -> None:
        """Discard previous left-finger evidence before closing the jaws.

        Returns:
            None.
        """
        for name in ("l_l", "l_r"):
            self.evidence.pop(name, None)

    def on_contact_report(self, contact_headers, contact_data) -> None:
        """Record solver-reported contacts between the chip and finger links.

        Args:
            contact_headers: PhysX contact-pair headers for this update.
            contact_data: Flat PhysX contact-point array referenced by headers.

        Returns:
            None.
        """
        self.callback_count += 1
        for header in contact_headers:
            paths = tuple(
                self._physics_path(value)
                for value in (
                    header.actor0,
                    header.actor1,
                    header.collider0,
                    header.collider1,
                )
            )
            if int(header.num_contact_data) > 0:
                start = int(header.contact_data_offset)
                stop = start + int(header.num_contact_data)
                all_points = [
                    self._contact_point(contact_data[index])
                    for index in range(start, stop)
                ]
                key = " | ".join(sorted(set(path for path in paths if path)))
                previous = self.all_contact_pairs.get(key, {})
                self.all_contact_pairs[key] = {
                    "last_update_frame": self.frame,
                    "maximum_impulse_ns": max(
                        max(
                            (point["impulse_ns"] for point in all_points),
                            default=0.0,
                        ),
                        float(previous.get("maximum_impulse_ns", 0.0)),
                    ),
                    "paths": paths,
                    "points": all_points,
                }
            finger_name = next(
                (
                    name
                    for name, prefix in self.finger_prefixes.items()
                    if any(path.startswith(prefix) for path in paths)
                ),
                None,
            )
            if finger_name is None or int(header.num_contact_data) <= 0:
                continue
            start = int(header.contact_data_offset)
            stop = start + int(header.num_contact_data)
            points = [self._contact_point(contact_data[index]) for index in range(start, stop)]
            maximum_impulse = max((point["impulse_ns"] for point in points), default=0.0)
            left_paths = tuple(
                path for path in paths
                if path.startswith(f"{self.object_path.rsplit('/', 1)[0]}/__never__")
                or (
                    path.startswith(self.finger_prefixes["l_l"].rsplit("/", 1)[0])
                    and ("_l" in path or "gripper_l" in path)
                )
            )
            if left_paths and not any(path.startswith(self.object_path) for path in paths):
                key = " | ".join(sorted(set(path for path in paths if path)))
                previous_obstruction = self.left_arm_obstructions.get(key, {})
                self.left_arm_obstructions[key] = {
                    "last_update_frame": self.frame,
                    "maximum_impulse_ns": max(
                        maximum_impulse,
                        float(previous_obstruction.get("maximum_impulse_ns", 0.0)),
                    ),
                    "paths": paths,
                    "points": points,
                }
            observation = {
                "last_update_frame": self.frame,
                "maximum_impulse_ns": maximum_impulse,
                "paths": paths,
                "points": points,
            }
            self.diagnostics[finger_name] = observation
            if not any(path.startswith(self.object_path) for path in paths):
                continue
            previous = self.evidence.get(finger_name, {})
            minimum_separation = min(
                (float(point["separation_m"]) for point in points), default=0.0
            )
            self.evidence[finger_name] = {
                **observation,
                "maximum_impulse_ns": max(
                    maximum_impulse,
                    float(previous.get("maximum_impulse_ns", 0.0)),
                ),
                "minimum_separation_m": min(
                    minimum_separation,
                    float(previous.get("minimum_separation_m", 0.0)),
                ),
            }

    def current_contacts(self, maximum_age_frames: int = 8) -> dict[str, bool]:
        """Return recent real-contact state for all four finger links.

        Args:
            maximum_age_frames: Maximum evidence age considered current.

        Returns:
            Mapping from logical finger name to current-contact state.
        """
        return {
            name: (
                name in self.evidence
                and self.frame - int(self.evidence[name]["last_update_frame"])
                <= maximum_age_frames
            )
            for name in self.finger_prefixes
        }

    def has_opposing_grasp(self, arm: str = "l") -> bool:
        """Verify current contacts on opposing sides of the closing axis.

        Returns:
            ``True`` only when both left fingers have sufficiently lateral,
            opposing solver-reported contact normals.
        """
        contacts = self.current_contacts()
        names = (f"{arm}_l", f"{arm}_r")
        if not (contacts[names[0]] and contacts[names[1]]):
            return False
        directions: dict[str, float] = {}
        for name in names:
            normals = [
                point["normal"]
                for point in self.evidence.get(name, {}).get("points", ())
                if point.get("normal")
                # Contact generation uses a 1 mm offset.  Keep a small
                # numerical margin so valid pad contacts are not discarded
                # merely because they have not yet penetrated the mesh.
                and float(point.get("separation_m", 1.0)) <= 0.0015
            ]
            projections = [
                sum(float(normal[index]) * self.closing_axis[index] for index in range(3))
                for normal in normals
            ]
            strong = [projection for projection in projections if abs(projection) >= 0.70]
            if len(strong) < 2:
                return False
            positive = sum(1 for projection in strong if projection > 0.0)
            negative = len(strong) - positive
            directions[name] = (
                sum(strong)
                if positive == negative
                else (1.0 if positive > negative else -1.0)
            )
        return directions[names[0]] * directions[names[1]] < 0.0

    def has_opposing_left_grasp(self) -> bool:
        """Backward-compatible left-arm grasp query."""
        return self.has_opposing_grasp("l")

    @staticmethod
    def _physics_path(encoded_path: int) -> str:
        """Decode a PhysX actor or collider identifier into a USD path.

        Args:
            encoded_path: Integer path identifier supplied by PhysX.

        Returns:
            USD path string, or an empty string when decoding fails.
        """
        try:
            return str(PhysicsSchemaTools.intToSdfPath(encoded_path))
        except Exception:
            return ""

    @staticmethod
    def _contact_point(item) -> dict[str, Any]:
        """Convert one PhysX contact datum into JSON-safe evidence.

        Args:
            item: PhysX contact datum.

        Returns:
            Contact position, normal, separation, and impulse magnitude.
        """
        impulse = item.impulse
        try:
            magnitude = float(impulse.GetLength())
        except AttributeError:
            try:
                magnitude = float(abs(impulse))
            except TypeError:
                magnitude = 0.0
        position = getattr(item, "position", None)
        normal = getattr(item, "normal", None)
        return {
            "position_m": (
                [float(value) for value in position] if position is not None else None
            ),
            "normal": [float(value) for value in normal] if normal is not None else None,
            "separation_m": float(getattr(item, "separation", 0.0)),
            "impulse_ns": magnitude,
        }
