from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED
from xml.sax.saxutils import escape

OUT = Path("YuMi_Planning_Explanation.docx")

MATRIX_EQUATIONS = {
    "cube": [("text", "p_cube = "), ("matrix", ["x_c", "y_c", "z_c"])],
    "pick": [("text", "p_pick = "), ("matrix", ["x_c + Δx_pick", "y_c + Δy_pick", "z_c"])],
    "approach": [
        ("text", "p_approach = p_pick + "), ("matrix", ["0", "0", "h"]),
        ("text", " = "), ("matrix", ["x_c + Δx_pick", "y_c + Δy_pick", "z_c + h"]),
    ],
    "lift": [
        ("text", "p_lift = p_pick + "), ("matrix", ["0", "0", "h"]),
        ("text", " = "), ("matrix", ["x_c + Δx_pick", "y_c + Δy_pick", "z_c + h"]),
    ],
    "place": [("text", "p_place = "), ("matrix", ["x_place + Δx_place", "y_place + Δy_place", "z_place"])],
    "place_above": [
        ("text", "p_place-above = p_place + "), ("matrix", ["0", "0", "h"]),
        ("text", " = "), ("matrix", ["x_place + Δx_place", "y_place + Δy_place", "z_place + h"]),
    ],
}

sections = [
    ("title", "Planning in the YuMi Autonomous Pick-and-Place Simulation"),
    ("subtitle", "Task planning, motion planning, calculations, and their place in the complete robotic system"),
    ("h1", "1. The complete robotics pipeline"),
    ("p", "Planning is the middle part of the autonomous system. It connects what the robot perceives to what the robot physically executes in Isaac Sim."),
    ("flow", "SIMULATED WORLD → RGB-D PERCEPTION → COORDINATE TRANSFORMATION → TASK PLANNING → MOTION PLANNING → SAFETY PREFLIGHT → TRAJECTORY EXECUTION → GRASP/PLACE VERIFICATION → RECOVERY OR COMPLETION"),
    ("h2", "What comes before planning"),
    ("bullet", "Simulation and robot model: Isaac Sim provides the YuMi model, joints, gripper, table, cube, sensors, and contact physics."),
    ("bullet", "RGB-D perception: the rendered color and depth images are used to estimate the cube position. Planning does not begin with a fixed cube location; it begins with an observation."),
    ("bullet", "Observation validation: the code checks that the observation is recent, finite, from the expected camera source, and inside the accepted operating region. Invalid perception fails closed before motion."),
    ("bullet", "Frame calibration: the perceived world position is transformed into the YuMi base coordinate frame so that camera measurements and robot kinematics refer to the same physical location."),
    ("h2", "What comes after planning"),
    ("bullet", "Safety preflight: the proposed trajectory is sampled and checked for workspace, table, obstacle, self-collision, velocity, acceleration, and jerk violations."),
    ("bullet", "Control and execution: accepted joint targets are sent to the simulated YuMi joint drives at approximately 60 Hz, together with gripper commands."),
    ("bullet", "Physics interaction: Isaac/PhysX simulates finger contact, friction, cube motion, payload, and placement."),
    ("bullet", "Verification and recovery: the system checks whether the cube was lifted and placed successfully. If needed, it observes again and replans from the current robot state."),

    ("h1", "2. Task planning: deciding what must happen"),
    ("p", "Task planning is the high-level organization of the job. In this project it is a deterministic state machine implemented by PickPlaceSequence. It does not search for an abstract sequence because the required pick-and-place procedure is already known."),
    ("flow", "Approach above cube → Descend → Settle open → Close gripper → Lift → Transport → Lower → Hold → Release → Retreat → Final settle"),
    ("p", "Every phase defines three things: a phase name, an arm target, and a gripper opening. The configured number of simulation frames determines how long each phase lasts. Therefore the current frame identifies the active task phase and the command that should be produced."),
    ("h2", "Why this sequence is useful"),
    ("bullet", "The robot approaches from above instead of moving sideways into the object."),
    ("bullet", "The gripper remains open during approach and descent, closes only at the pick pose, and stays closed during lift and transport."),
    ("bullet", "The robot lowers before release, avoiding a drop from unnecessary height."),
    ("bullet", "The final retreat separates the gripper from the placed object."),

    ("h1", "3. Converting perception into task-space targets"),
    ("p", "Suppose perception estimates the center of the cube as:"),
    ("eq", "Compact form:   p_cube = [x_c, y_c, z_c]ᵀ"),
    ("matrixeq", "cube"),
    ("p", "The superscript T means transpose. The expression inside square brackets is first written horizontally as a row. Transposing it produces the equivalent vertical column vector shown on the right. In robotics, positions are normally represented as column vectors so they can be used directly in matrix and coordinate-transformation calculations."),
    ("p", "The symbols x_c, y_c, and z_c are the cube coordinates: x_c gives its position along the x-axis, y_c gives its position along the y-axis, and z_c gives its height along the z-axis. The subscript c means cube."),
    ("p", "The code applies calibrated grasp corrections in the horizontal plane and constructs several tool-center-point (TCP) targets. A simplified description is:"),
    ("eq", "Compact form:   p_pick = [x_c + Δx_pick, y_c + Δy_pick, z_c]ᵀ"),
    ("matrixeq", "pick"),
    ("p", "This is the corrected grasp position. Δ (capital Greek delta) means a small change or correction. Therefore Δx_pick and Δy_pick compensate for small horizontal offsets between the detected cube center and the best TCP contact point. The z-coordinate is unchanged in this simplified expression."),
    ("eq", "Compact form:   p_approach = p_pick + [0, 0, h]ᵀ"),
    ("matrixeq", "approach"),
    ("p", "The approach point keeps the corrected pick x- and y-coordinates but adds the clearance height h to z. The zeros mean that no horizontal displacement is added. The robot therefore approaches from directly above the cube."),
    ("eq", "Compact form:   p_lift = p_pick + [0, 0, h]ᵀ"),
    ("matrixeq", "lift"),
    ("p", "The lift target has the same numerical form as the approach target, but it occurs after the gripper closes. It tells the robot to raise the grasped cube vertically by h while maintaining its horizontal position."),
    ("eq", "Compact form:   p_place = [x_place + Δx_place, y_place + Δy_place, z_place]ᵀ"),
    ("matrixeq", "place"),
    ("p", "This is the corrected release position. x_place, y_place, and z_place describe the requested placement location, while Δx_place and Δy_place provide the calibrated horizontal TCP corrections used for placement."),
    ("eq", "Compact form:   p_place-above = p_place + [0, 0, h]ᵀ"),
    ("matrixeq", "place_above"),
    ("p", "The place-above target is directly over the final placement point. The robot transports the cube to this safe clearance point before lowering it to p_place. After release, the robot retreats toward the same above-placement region."),
    ("p", "In all of these equations, p denotes a three-dimensional position vector, T denotes transpose, h denotes vertical clearance, and Δ denotes a calibrated correction. Each position is also paired with a desired gripper orientation. The grasp is attempted upright first; small tilted orientations are tried if the upright solution is not feasible."),
    ("note", "Important distinction: these are Cartesian or task-space targets. They specify where the gripper should be, not yet how the seven robot joints should be positioned."),

    ("h1", "4. Inverse kinematics: calculating joint angles"),
    ("p", "YuMi is commanded through joint angles, so every desired gripper pose must be converted into a seven-joint configuration:"),
    ("eq", "q = [q₁, q₂, q₃, q₄, q₅, q₆, q₇]ᵀ"),
    ("p", "Forward kinematics predicts the gripper pose produced by a candidate joint configuration:"),
    ("eq", "x_current = f(q)"),
    ("p", "The solver compares this predicted pose with the target pose. The error vector contains both position error and orientation error:"),
    ("eq", "e = x_target − f(q)"),
    ("p", "The code uses a damped-least-squares numerical IK update. In conceptual form:"),
    ("eq", "Δq = Jᵀ (J Jᵀ + λ²I)⁻¹ e"),
    ("eq", "q_next = q_current + Δq"),
    ("p", "J is the robot Jacobian, which relates small joint movements to small gripper movements. λ is damping that improves numerical stability near singular or difficult configurations. The calculation repeats until position and orientation errors fall inside their tolerances."),
    ("h2", "How the code makes IK more robust"),
    ("bullet", "Multi-start solving: if one initial joint guess fails, the solver tries other safe starting configurations."),
    ("bullet", "Sequential seeding: the solution of one target becomes the starting guess for the next nearby target. This encourages continuous robot postures."),
    ("bullet", "Deviation checks: solutions too far from a stable posture are rejected even if the TCP target is approximately reached."),
    ("bullet", "Adaptive grasp orientation: upright is preferred, with small-tilt alternatives used only when needed."),
    ("p", "For the descent, the code creates targets about every 5 mm. Each waypoint is solved from the preceding waypoint's joint solution. This is easier and more reliable than asking IK to jump directly from the approach configuration to contact, especially near workspace boundaries."),

    ("h1", "5. Motion planning: calculating a path between configurations"),
    ("p", "After IK provides meaningful endpoint configurations, motion planning determines the intermediate configurations and their timing. The project uses a hybrid strategy because large free-space motion and precise contact motion have different requirements."),
    ("h2", "A. Free-space movements with cuMotion"),
    ("p", "cuMotion's GraphBasedMotionPlanner plans the initial recovery-to-approach path and the loaded transport path from lift to above the placement point. It searches robot configuration space for a feasible route between the start and goal joint configurations while considering the modeled robot and environment."),
    ("p", "The result is a series of collision-aware joint-space waypoints. The code converts this path into a minimal-time joint trajectory with configured maximum joint velocities and accelerations, then samples it for execution."),
    ("h2", "B. Constrained motion close to contact"),
    ("p", "Descent, lift, lowering, and retreat use controlled Cartesian-style paths. These phases prioritize predictable vertical tool movement near the cube and table. The descent additionally uses the 5 mm IK ladder described above."),
    ("note", "Why hybrid planning? cuMotion is valuable for finding safe routes through free space, while constrained waypoint motion gives direct control over the gripper direction during grasp and placement."),

    ("h1", "6. Smoothing and time parameterization"),
    ("p", "A geometric path says where the robot travels, but execution also needs to say when it reaches each point. The task sequence uses the quintic minimum-jerk progress function:"),
    ("eq", "s(τ) = 10τ³ − 15τ⁴ + 6τ⁵,     0 ≤ τ ≤ 1"),
    ("p", "τ is normalized phase time: 0 at the beginning and 1 at the end. The progress value s is used to interpolate between two joint configurations:"),
    ("eq", "q(τ) = q_start + s(τ)(q_goal − q_start)"),
    ("p", "This profile begins and ends with zero velocity and zero acceleration, producing gradual starts and stops instead of abrupt commands. cuMotion free-space paths use their own minimal-time parameterization under the specified velocity and acceleration bounds; the sampled path is then integrated into the same task sequence."),

    ("h1", "7. Preflight validation before the robot moves"),
    ("p", "The planner does not assume that an IK solution is automatically safe. It samples intermediate points along the proposed trajectory and evaluates several independent conditions."),
    ("bullet", "TCP workspace: x, y, and z must remain inside configured operating limits."),
    ("bullet", "Table clearance: the gripper must not pass below the permitted TCP height."),
    ("bullet", "Obstacle clearance: the TCP safety radius must remain outside modeled obstacles."),
    ("bullet", "Full-link collision checking: sampled robot-link geometry is checked against the table, obstacles, and nonadjacent robot links."),
    ("bullet", "Dynamic limits: joint velocity, acceleration, and jerk are calculated from consecutive samples and compared with configured limits."),
    ("p", "For a control period Δt, the basic discrete calculations are conceptually:"),
    ("eq", "velocity:      q̇ₖ ≈ (qₖ − qₖ₋₁) / Δt"),
    ("eq", "acceleration:  q̈ₖ ≈ (q̇ₖ − q̇ₖ₋₁) / Δt"),
    ("eq", "jerk:          q⃛ₖ ≈ (q̈ₖ − q̈ₖ₋₁) / Δt"),
    ("p", "If any sampled point fails, the plan is rejected before execution. This is called fail-closed behavior."),

    ("h1", "8. Execution, feedback, and replanning"),
    ("p", "Once accepted, the trajectory is executed phase by phase. At each control update, the sequence returns the active phase, seven target joint angles, and gripper target. Isaac joint drives execute these commands while PhysX calculates contacts and object motion."),
    ("p", "Planning is not performed only once. After the gripper closes, the system can verify the object's measured state and replan the lift/transport portion. If a pick attempt fails, a fresh RGB-D observation is taken and a new plan is calculated from the robot's current pose. This makes the architecture closed-loop at important task boundaries, even though each short trajectory segment is executed from a precomputed plan."),

    ("h1", "9. A compact worked example"),
    ("p", "If the camera detects the cube at [0.45, −0.20, 0.08] m and the vertical clearance is h = 0.10 m, the simplified pick targets become:"),
    ("eq", "p_pick = [0.45, −0.20, 0.08]ᵀ m"),
    ("eq", "p_approach = p_lift = [0.45, −0.20, 0.18]ᵀ m"),
    ("p", "The IK solver calculates a seven-angle configuration for each pose. The 10 cm descent may be divided into roughly 5 mm Cartesian steps, with each new joint solution seeded from the previous one. The resulting configurations are smoothed, checked for collisions and dynamic limits, and only then sent to the simulated robot."),

    ("h1", "10. Suggested PowerPoint wording"),
    ("h2", "Short slide version"),
    ("quote", "Perception estimates the cube pose, and calibration expresses it in the YuMi base frame. The task planner converts the job into approach, grasp, lift, transport, place, and retreat phases. Numerical inverse kinematics calculates seven YuMi joint angles for each Cartesian target. cuMotion plans collision-aware free-space paths, while closely spaced Cartesian waypoints control precise contact motion. The trajectory is time-parameterized, sampled, and checked for workspace, collision, velocity, acceleration, and jerk limits before execution. Verification can trigger a new observation and replanning."),
    ("h2", "One-sentence takeaway"),
    ("quote", "Task planning decides the ordered actions; motion planning converts perceived task targets into safe, smooth, time-based joint trajectories that the simulated YuMi can execute."),

    ("h1", "11. Key terms for questions during a presentation"),
    ("bullet", "Task space / Cartesian space: describes the desired gripper position and orientation."),
    ("bullet", "Joint space / configuration space: describes the robot using its seven joint angles."),
    ("bullet", "Forward kinematics: calculates gripper pose from joint angles."),
    ("bullet", "Inverse kinematics: calculates joint angles for a desired gripper pose."),
    ("bullet", "Jacobian: locally relates joint motion to gripper motion."),
    ("bullet", "Waypoint: an intermediate configuration or Cartesian target along a path."),
    ("bullet", "Trajectory: a path with timing, velocity, and acceleration information."),
    ("bullet", "Preflight: validation of the complete proposed motion before commands are executed."),
    ("bullet", "Closed-loop recovery: using new feedback to replan after an observed failure or state change."),
]

def run(text, bold=False, italic=False, size=None, color=None, font="Aptos"):
    props = [f'<w:rFonts w:ascii="{font}" w:hAnsi="{font}"/>']
    if bold: props.append('<w:b/>')
    if italic: props.append('<w:i/>')
    if size: props.append(f'<w:sz w:val="{size}"/><w:szCs w:val="{size}"/>')
    if color: props.append(f'<w:color w:val="{color}"/>')
    content = '<w:br/>'.join(
        f'<w:t xml:space="preserve">{escape(line)}</w:t>' for line in text.split("\n")
    )
    return f'<w:r><w:rPr>{"".join(props)}</w:rPr>{content}</w:r>'

def omml_run(text):
    return f'<m:r><m:rPr><m:sty m:val="p"/></m:rPr><m:t xml:space="preserve">{escape(text)}</m:t></m:r>'

def omml_matrix(rows):
    matrix_rows = "".join(
        f'<m:mr><m:e>{omml_run(value)}</m:e></m:mr>' for value in rows
    )
    return (
        '<m:d><m:dPr><m:begChr m:val="["/><m:endChr m:val="]"/>'
        '<m:grow m:val="1"/></m:dPr><m:e><m:m><m:mPr>'
        '<m:baseJc m:val="center"/></m:mPr>' + matrix_rows +
        '</m:m></m:e></m:d>'
    )

def matrix_equation(key):
    pieces = []
    for kind, value in MATRIX_EQUATIONS[key]:
        pieces.append(omml_run(value) if kind == "text" else omml_matrix(value))
    return (
        '<w:p><w:pPr><w:jc w:val="center"/><w:spacing w:before="100" w:after="120"/>'
        '<w:shd w:val="clear" w:fill="EAF2F8"/></w:pPr>'
        '<m:oMathPara><m:oMath>' + "".join(pieces) + '</m:oMath></m:oMathPara></w:p>'
    )

def para(kind, text):
    if kind == "matrixeq":
        return matrix_equation(text)
    if kind == "title":
        return f'<w:p><w:pPr><w:jc w:val="center"/><w:spacing w:after="180"/></w:pPr>{run(text, True, False, 36, "17365D")}</w:p>'
    if kind == "subtitle":
        return f'<w:p><w:pPr><w:jc w:val="center"/><w:spacing w:after="360"/></w:pPr>{run(text, False, True, 22, "555555")}</w:p>'
    if kind == "h1":
        return f'<w:p><w:pPr><w:keepNext/><w:spacing w:before="300" w:after="120"/><w:outlineLvl w:val="0"/></w:pPr>{run(text, True, False, 28, "17365D")}</w:p>'
    if kind == "h2":
        return f'<w:p><w:pPr><w:keepNext/><w:spacing w:before="200" w:after="80"/><w:outlineLvl w:val="1"/></w:pPr>{run(text, True, False, 23, "2F5597")}</w:p>'
    if kind == "bullet":
        return f'<w:p><w:pPr><w:ind w:left="540" w:hanging="270"/><w:spacing w:after="80"/></w:pPr>{run("•  " + text, size=21)}</w:p>'
    if kind == "eq":
        return f'<w:p><w:pPr><w:jc w:val="center"/><w:spacing w:before="90" w:after="110"/><w:shd w:val="clear" w:fill="EAF2F8"/></w:pPr>{run(text, False, False, 22, "17365D", "Consolas")}</w:p>'
    if kind == "flow":
        return f'<w:p><w:pPr><w:jc w:val="center"/><w:spacing w:before="120" w:after="160"/><w:shd w:val="clear" w:fill="D9EAF7"/></w:pPr>{run(text, True, False, 20, "17365D")}</w:p>'
    if kind == "note":
        return f'<w:p><w:pPr><w:ind w:left="360" w:right="360"/><w:spacing w:before="100" w:after="120"/><w:shd w:val="clear" w:fill="FFF2CC"/></w:pPr>{run("Note: " + text, False, True, 20, "594300")}</w:p>'
    if kind == "quote":
        return f'<w:p><w:pPr><w:ind w:left="360" w:right="360"/><w:spacing w:before="100" w:after="140"/><w:shd w:val="clear" w:fill="E2F0D9"/></w:pPr>{run(text, False, True, 21, "1F4E2C")}</w:p>'
    return f'<w:p><w:pPr><w:spacing w:after="110" w:line="300" w:lineRule="auto"/></w:pPr>{run(text, size=21)}</w:p>'

body = "".join(para(k, t) for k, t in sections)
document = f'''<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<w:document xmlns:w="http://schemas.openxmlformats.org/wordprocessingml/2006/main" xmlns:m="http://schemas.openxmlformats.org/officeDocument/2006/math"><w:body>{body}<w:sectPr><w:pgSz w:w="12240" w:h="15840"/><w:pgMar w:top="1080" w:right="1080" w:bottom="1080" w:left="1080"/><w:cols w:space="720"/></w:sectPr></w:body></w:document>'''

content_types = '''<?xml version="1.0" encoding="UTF-8" standalone="yes"?><Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="xml" ContentType="application/xml"/><Override PartName="/word/document.xml" ContentType="application/vnd.openxmlformats-officedocument.wordprocessingml.document.main+xml"/><Override PartName="/docProps/core.xml" ContentType="application/vnd.openxmlformats-package.core-properties+xml"/><Override PartName="/docProps/app.xml" ContentType="application/vnd.openxmlformats-officedocument.extended-properties+xml"/></Types>'''
rels = '''<?xml version="1.0" encoding="UTF-8" standalone="yes"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Id="rId1" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/officeDocument" Target="word/document.xml"/><Relationship Id="rId2" Type="http://schemas.openxmlformats.org/package/2006/relationships/metadata/core-properties" Target="docProps/core.xml"/><Relationship Id="rId3" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/extended-properties" Target="docProps/app.xml"/></Relationships>'''
core = '''<?xml version="1.0" encoding="UTF-8" standalone="yes"?><cp:coreProperties xmlns:cp="http://schemas.openxmlformats.org/package/2006/metadata/core-properties" xmlns:dc="http://purl.org/dc/elements/1.1/" xmlns:dcterms="http://purl.org/dc/terms/"><dc:title>Planning in the YuMi Autonomous Pick-and-Place Simulation</dc:title><dc:subject>Task and motion planning explanation</dc:subject><dc:creator>YuMi Simulation Project</dc:creator><dc:description>Presentation-friendly explanation based on the project implementation.</dc:description></cp:coreProperties>'''
app = '''<?xml version="1.0" encoding="UTF-8" standalone="yes"?><Properties xmlns="http://schemas.openxmlformats.org/officeDocument/2006/extended-properties"><Application>Microsoft Office Word</Application></Properties>'''

with ZipFile(OUT, "w", ZIP_DEFLATED) as z:
    z.writestr("[Content_Types].xml", content_types)
    z.writestr("_rels/.rels", rels)
    z.writestr("word/document.xml", document)
    z.writestr("docProps/core.xml", core)
    z.writestr("docProps/app.xml", app)
print(OUT.resolve())
