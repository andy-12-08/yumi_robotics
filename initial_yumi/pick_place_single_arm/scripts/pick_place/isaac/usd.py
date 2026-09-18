"""Shared USD primitives used by Isaac Sim adapters."""

from typing import Any


def set_attribute(
    prim: Any,
    name: str,
    value: Any,
    type_name: Any = None,
) -> None:
    """Set an existing USD attribute or create a typed attribute.

    Args:
        prim: Target USD prim.
        name: Attribute name.
        value: Value written to the attribute.
        type_name: USD type used when the attribute must be created.
    """
    attribute = prim.GetAttribute(name)
    if not attribute and type_name is not None:
        attribute = prim.CreateAttribute(name, type_name)
    if attribute:
        attribute.Set(value)
