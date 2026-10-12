"""Declarative metadata shared by CLI help and completion.

This module deliberately contains no serial or robot-control code.  A command
description is safe to inspect during offline tests and cannot send anything to
the K230.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Tuple


RISK_READ = "read"
RISK_CONTROL = "control"
RISK_MOTION = "motion"
RISK_MAINTENANCE = "maintenance"
RISK_EMERGENCY = "emergency"


@dataclass(frozen=True)
class TokenSpec:
    """One literal or argument in a command grammar."""

    value: str
    argument: bool = False
    optional: bool = False
    aliases: Tuple[str, ...] = ()
    suggestions: Tuple[str, ...] = ()
    description: str = ""
    unit: str = ""
    range_text: str = ""

    def matches(self, token: str) -> bool:
        if self.argument:
            return True
        lowered = token.lower()
        return lowered == self.value.lower() or any(
            lowered == alias.lower() for alias in self.aliases)

    def completion_values(self) -> Tuple[str, ...]:
        if self.argument:
            return self.suggestions
        return (self.value,)

    def render(self) -> str:
        if not self.argument:
            return self.value
        wrapper = ("[", "]") if self.optional else ("<", ">")
        return "%s%s%s" % (wrapper[0], self.value, wrapper[1])


def literal(value: str, aliases=()) -> TokenSpec:
    return TokenSpec(value=value, aliases=tuple(aliases))


def argument(name: str, *, optional: bool = False, suggestions=(),
             description: str = "", unit: str = "",
             range_text: str = "") -> TokenSpec:
    return TokenSpec(
        value=name,
        argument=True,
        optional=optional,
        suggestions=tuple(suggestions),
        description=description,
        unit=unit,
        range_text=range_text,
    )


@dataclass(frozen=True)
class CommandSpec:
    """User-visible command metadata.

    The executable parser remains in :mod:`cli.command` during the incremental
    migration.  Help, categories and completion are already generated from
    these records, which prevents their definitions from drifting apart.
    """

    tokens: Tuple[TokenSpec, ...]
    category: str
    summary: str
    description: str = ""
    risk: str = RISK_READ
    requires: str = ""
    examples: Tuple[str, ...] = ()
    python_completions: Tuple[str, ...] = ()
    hidden: bool = False

    @property
    def usage(self) -> str:
        return " ".join(token.render() for token in self.tokens)

    @property
    def arguments(self) -> Tuple[TokenSpec, ...]:
        return tuple(token for token in self.tokens if token.argument)

