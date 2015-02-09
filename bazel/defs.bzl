"""Build macros for le_planners."""

load("@rules_cc//cc:defs.bzl", "cc_library")

def le_component_library(name, **kwargs):
    """A library whose translation units self-register components.

    Planners, vehicles, abstractions and multi-agent searches register
    themselves from static initialisers (LE_REGISTER_* macros). Nothing in the
    final binary references those objects directly, so a plain static library
    would let the linker drop them and the component would silently vanish
    from the registry. `alwayslink = True` keeps every object file.
    """
    kwargs["alwayslink"] = True
    cc_library(name = name, **kwargs)
