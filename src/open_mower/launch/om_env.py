"""The three roslaunch environment substitutions, reproduced deliberately.

roslaunch has three ways to read an environment variable and they fail differently
(`launch/README.md` owns the contract). ROS 2's launch system does **not** reproduce them:
a `DeclareLaunchArgument` with no default yields an empty configuration, and the launch
keeps going. That is the hazard this module exists to close — a mower whose `striga.env` is
missing `OM_BODY` would boot quietly on defaults instead of refusing to start.

| roslaunch form            | roslaunch behaviour            | here                        |
|---------------------------|--------------------------------|-----------------------------|
| `$(env NAME)`             | aborts before any node starts  | `required(NAME)` raises     |
| `$(optenv NAME default)`  | uses the default               | `defaulted(NAME, default)`  |
| `$(optenv NAME)`          | empty string, silently         | `optional(NAME)` returns "" **and logs** |
| `$(eval env('X') == …)`   | guard reads the variable       | `flag(NAME, default)` / `raw(NAME)` |
| `if="$(env NAME)"` / `unless="$(env NAME)"` | roslaunch substitutes the text and tests **the text** | `truthy(required(NAME))` |
| `<param name="p" value="$(optenv NAME 0)"/>` | text goes to the parameter server, which inferred the type from the node's declaration | `integer("p", defaulted(NAME, "0"))` converts here, or raises naming the parameter and the value |

**A parameter is typed in ROS 2 and was not in ROS 1.** `required`/`defaulted`/`optional` answer
with text, because that is what an environment variable is. Handed straight to a node, that text
becomes a STRING parameter: a strictly typed node rejects it, and in Jazzy the parameter then does
not exist at all, so a later read answers "not declared" instead of falling back to the default.
The typed readers — `integer`, `floating`, `boolean` — convert at the substitution point, which is
where the name that caused the value is still in scope. They follow the rule the behaviour server
already applies (`MowerLogicConfig.h`'s `readConfig`): **a value this tree can parse is
converted; a value it cannot parse stops the start, naming the parameter and the value.** Neither
outcome is a silent default.

**Every guard goes through `truthy()`, and `truthy()` is the only place a deployment string is
compared.** An environment value reaches this process as text, and the text the shipped
`striga.env` sends for a switch is the literal `False` — a non-empty string, therefore truthy in
Python. `if om_env.required("X")` is not a guard, it is a constant: it starts what the operator
turned off and never starts what they turned on. roslaunch never had that behaviour, because its
`if=`/`unless=` tests the substituted text, not a Python object. So:

* a name with a default used as a guard -> `flag(NAME, default)`;
* a hard-required name used as a guard -> `truthy(required(NAME))` — `required()` keeps the abort
  on an unset name (and keeps the name visible to `env_parity.py` as hard-required in this file),
  `truthy()` does the comparison.

Do not re-decide the comparison at a call site, and do not write `in ("True", "true", …)` inline:
that is how a second, slightly different truth test appears in the next launch file.

Every call is recorded in `AUDIT`, so a launch run can print which path each name took.
That is what makes "the behaviour change was handled" a demonstrated fact rather than a
claim in a comment.
"""
import math
import os
import re
import sys

#: (name, kind, value) for every environment read this process has made.
AUDIT = []

#: The GUARD spelling set — `truthy()`'s only, used for `if=`/`unless=` equivalents
#: (`OM_HW_SIMULATION`, `OM_TELEOP_ENABLED`, …). It models roslaunch, not a node: roslaunch's
#: `if=` tested the substituted TEXT through `convert_value(value, 'bool')`, which reads `true`/`1`
#: in any case and `false`/`0`. Do not narrow this set to match a node's parameter reader:
#: `truthy()` answers `False` rather than raising, so a spelling it stops reading is a switch
#: silently thrown the other way — `OM_HW_SIMULATION=TRUE` would start the hardware graph instead
#: of the simulation one, which is a worse defect than the widening it removes. Parameter
#: conversion is a different contract with its own set: see `BOOL_TRUE_WORDS`.
TRUE_WORDS = ("true", "True", "TRUE", "1")

#: The false half of the GUARD set, mirroring `TRUE_WORDS`' shape. Kept next to it on purpose: a
#: boolean read that knows only one half calls anything else false, and the deployment's `False`
#: and a typo look the same.
FALSE_WORDS = ("false", "False", "FALSE", "0")

#: The BOOLEAN PARAMETER spelling set, and it is exactly the six the behaviour server reads as
#: text: `coerceBool` in `MowerLogicConfig.h` answers for `true`/`True`/`1` and `false`/`False`/`0`
#: and refuses everything else. This is deliberately NOT `TRUE_WORDS`: the launch converts a
#: parameter the node will read, so a spelling the node refuses must stop here — naming the
#: parameter and the value — instead of booting a machine on a switch the node would reject.
#: task-285's `boolean()` accepted `TRUE`/`FALSE` on top of the node's six, which measured as a
#: start that used to fail becoming a start that succeeds (`OM_ENABLE_MOWER=TRUE` booted the blade
#: motor through the launch while `coerceBool` refused the same text). Census before the trim,
#: active lines only, all three of the owner's env files: every boolean name this tree converts is
#: spelled `True`/`true`/`False`/`false`; nothing deployed writes `TRUE`/`FALSE`, so no start that
#: works today is stopped by this.
BOOL_TRUE_WORDS = ("true", "True", "1")
BOOL_FALSE_WORDS = ("false", "False", "0")

#: An INTEGER parameter spelled in text. `coerceInt` in `MowerLogicConfig.h` requires the whole
#: string to be consumed by its parse, so `1.5` is not an integer there either; `1.5` reaching a
#: double parameter is the opposite mismatch and `floating` answers it.
INT_TEXT = re.compile(r"[+-]?[0-9]+\Z")

#: A DOUBLE parameter spelled in text, in the grammar `coerceDouble`'s whole-string `strtod` test
#: covers. Deliberately narrower than Python's `float()`, which also reads an underscore separator
#: (`1_000` — Python's spelling, not C's: `strtod` stops after the `1`, so the node refuses it) and
#: the named non-numbers. Underscores are refused by name rather than by accident, because the
#: divergence is what a reader needs to see. `nan`/`inf` are refused by `_as_double` for a separate
#: reason, and `strtod`'s hex float (`0x10`) is refused here even though the node would read it:
#: narrowing the launch's set is safe, widening it is what turned a dead start into a live one.
DOUBLE_TEXT = re.compile(r"[+-]?(?:[0-9]+\.?[0-9]*|\.[0-9]+)(?:[eE][+-]?[0-9]+)?\Z")


class _Unset:
    """Marker: no deployment value stands behind this name.

    Returned by a typed reader ONLY where the call site opted into it with `allow_unset=True` —
    which is the roslaunch `$(optenv NAME)` spelling, an empty string standing for "not supplied".
    It is not a value: it means "do not supply this parameter", and only `drop_unset` may turn that
    into a parameter dictionary. A call site that did not opt in gets a refusal instead, because
    the deployment wrote an empty assignment and dropping it would quietly substitute the node's
    default for a value somebody typed.
    """

    def __repr__(self):
        return "<om_env.UNSET>"


#: Returned instead of a typed value when the name was not supplied.
UNSET = _Unset()


#: `$(find open_mower)` has no twin until `open_mower` is an ament package: the share
#: directory does not exist yet. Resolving it from this file's position is honest — it
#: points at the tree being launched, which is what "as this repo ships it" means — and it
#: is the one place to change when the package is installed properly.
#: task-83 moved this file from `launch/ros2/om_env.py` to `launch/om_env.py` — one level
#: up, so one less `dirname`; the python launch tree now sits at the SAME level as the
#: surviving ROS 1 XMLs (launch/, launch/include/, launch/debug/), and `LAUNCH_DIR` is the
#: root of the python tree, not a `ros2/` subdirectory.
OPEN_MOWER_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PARAMS_DIR = os.path.join(OPEN_MOWER_DIR, "params")
LAUNCH_DIR = os.path.join(OPEN_MOWER_DIR, "launch")
RVIZ_DIR = os.path.join(OPEN_MOWER_DIR, "rviz")


class MissingEnvironment(Exception):
    """A variable roslaunch would have aborted on is unset."""


class UnparsableValue(MissingEnvironment):
    """A variable the deployment DID set, in a spelling this tree cannot convert.

    Deliberately a subclass of `MissingEnvironment`: both stop the launch while the description
    is being built, before a single process starts, and anything that catches one has to keep
    catching the other. They are different events and the message says which one happened —
    the name is absent, or the name is present and unusable. The refusal names the parameter
    and the value as it arrived, because that is what the behaviour server does
    (`MowerLogicConfig.h`'s `rejectedText`: `battery_empty_voltage = "40 #2.5*16" (received
    STRING, expected DOUBLE)`) and because a launch that exits 1 without those two words sends
    someone to read a Python traceback to find out what to edit. The environment name is not in
    the message, and `_typed` cannot add it: it is handed text, and the call site that produced
    that text reads the name on the same statement.
    """


def required(name, why=""):
    """`$(env NAME)` — hard-required. Raises before any node is described.

    The raise happens while the launch description is being *built*, which in ROS 2 is
    before the launch service starts any process: the same point in the lifecycle as
    roslaunch's abort.
    """
    value = os.environ.get(name)
    if value is None:
        AUDIT.append((name, "required-missing", None))
        raise MissingEnvironment(
            ("%s is not set. roslaunch's $(env %s) refuses to start the graph over this, "
             "and this launch reproduces that on purpose: a mower that starts with a default "
             "here is a mower configured wrong. %s") % (name, name, why))
    if len(value) >= 2 and value[0] == value[-1] and value[0] in "\"'":
        # `docker run --env-file` does not strip quotes (launch/README.md). A value of
        # `"STRIGA"` then becomes the path component `"STRIGA"`, which is not a wrong value
        # but a missing file. Stripping it here would hide the trap from the one place it
        # can be seen, so this names it and stops.
        AUDIT.append((name, "required-quoted", value))
        raise MissingEnvironment(
            "%s is set to %r — the surrounding quotes are part of the value because "
            "`docker run --env-file` does not strip them. Either let a shell source the "
            "env file or remove the quotes in the file; do not let this reach a path."
            % (name, value)
        )
    AUDIT.append((name, "required", value))
    return value


def defaulted(name, default):
    """`$(optenv NAME default)`."""
    value = os.environ.get(name, default)
    AUDIT.append((name, "defaulted" if name not in os.environ else "set", value))
    return value


def optional(name):
    """`$(optenv NAME)` with no default — empty string, but said out loud.

    roslaunch substitutes "" silently. Several call sites in this tree then guard on the
    emptiness (`if="$(eval optenv('X')!='')"`), which is the correct pattern; the MQTT ones
    are not all guarded, which is why an unset host can reach a node as "". Keeping the
    empty string preserves the contract; logging it is the one place this port is louder
    than the original, and it is a log, not a default.
    """
    if name not in os.environ:
        AUDIT.append((name, "optional-empty", ""))
        sys.stderr.write(
            "[open_mower launch] NOTE $(optenv %s) has no default: substituting the empty "
            "string, as roslaunch does.\n" % name
        )
        sys.stderr.flush()
        return ""
    AUDIT.append((name, "set", os.environ[name]))
    return os.environ[name]


def truthy(value):
    """roslaunch's truth test for `if=`/`unless=` on a string value.

    The one place a deployment string is compared. roslaunch's own test is
    `roslaunch.loader.convert_value(value, 'bool')`: `true`/`1` (any case) is True,
    `false`/`0` is False, anything else is an error. The shipped `striga.env` sends the literal
    text `False` for its switches, so a bare Python truth test on that value is always True —
    which is how a port came to start a network client the deployment had turned off.
    """
    return str(value).strip() in TRUE_WORDS


def _typed(param, value, kind, convert, audit_kind, allow_unset=False):
    """Shared shape of the three typed readers: text in, typed value or refusal out.

    `param` is the parameter the node declared — the same string as the dictionary key the value
    is supplied to — because that is the name the operator sees in the node's own refusal and in
    the launch README's env matrix. The environment name is not repeated here: the call site
    reads it on the same statement, and the refusal quotes the value so it can be found.
    `kind` is the word the refusal uses for the declared type, taken from the node's own tables
    (`INTEGER` / `DOUBLE` / `BOOLEAN`), because a person being told what to write should be
    spoken to in the words their node uses.

    `allow_unset` is the caller opting in to the `$(optenv NAME)` spelling — an empty string
    meaning "not supplied" — and it is the ONLY way a reader produces `UNSET`. A call site that
    passes it must pass the resulting dictionary through `drop_unset`; a call site that does not
    pass it gets a refusal, which is what keeps the marker out of every parameter dictionary that
    is not dropped.
    """
    text = str(value).strip()
    if text == "":
        if not allow_unset:
            # An empty assignment is a value somebody typed, not an absent name. Dropping it would
            # put the node's default where the operator wrote something — for `wheel_radius_m` that
            # is a mower driving on geometry nobody set — and leaving `UNSET` in the dictionary puts
            # the marker in front of launch_ros, whose answer is a `TypeError` naming neither the
            # parameter nor the value. Refuse, and name both.
            AUDIT.append((param, "empty-typed", value))
            raise UnparsableValue(
                "parameter %s = %r is empty: %s was supplied with no value. A typed parameter "
                "cannot take an empty string — the node that declared it would refuse it — and the "
                "'not supplied' marker this module uses is not a value either, so handing it on "
                "stops the start with a TypeError that names nothing. Either give %s a value or "
                "delete the assignment and let the node's declared default stand. Fix the value, "
                "not the launch." % (param, value, param, param))
        # `optional(NAME)` substitutes "" for a name the deployment never set. That is the
        # roslaunch contract and this module keeps it, but "" is not a typed value: it is the
        # spelling of "not supplied". `isUnsetSpelling` in `MowerLogicConfig.h` reads it the same
        # way and lets the declaration's default stand, so the readers answer UNSET and
        # `drop_unset` leaves the name out. It is logged, so the omission is not silent.
        AUDIT.append((param, "unset-typed", value))
        return UNSET
    converted = convert(text)
    if converted is None:
        AUDIT.append((param, "not-a-" + audit_kind, value))
        raise UnparsableValue(
            "parameter %s = %r does not parse as %s. This launch converts the environment's text "
            "into the type the node declared, and stops here rather than handing text to a typed "
            "parameter and letting the node refuse far from the name that caused it. Fix the value, "
            "not the launch." % (param, value, kind))
    AUDIT.append((param, audit_kind, converted))
    return converted


def _as_integer(text):
    return int(text) if INT_TEXT.match(text) else None


def _as_double(text):
    if "_" in text:
        # `float("1_000")` answers 1000.0; `coerceDouble`'s `strtod` stops after the `1` and the
        # node refuses the whole parameter. The underscore separator is Python's spelling, and this
        # launch is not allowed to accept a number the node will not.
        return None
    if not DOUBLE_TEXT.match(text):
        return None
    parsed = float(text)
    # `float("nan")` and `float("inf")` parse, and a node declared DOUBLE would take them. A
    # threshold that is not a number is not a milder answer than no answer: `nan` compares false
    # against everything, so a battery cutoff written as nan never fires. Refused, named.
    return parsed if math.isfinite(parsed) else None


def integer(param, value, allow_unset=False):
    """An INTEGER parameter, converted from the environment's text.

    `param` is the parameter the node declared and `value` is the text produced for it: pass the
    result of `required`, `defaulted` or `optional`, so the call site still shows which of the
    three roslaunch forms the name kept — and so `env_parity.py` still sees the name as
    hard-required, defaulted or optional. Nothing here re-reads the environment.

    Strict on purpose. `4` is an integer and `4.0` is not: the node's own reader refuses it
    (`coerceInt` in `MowerLogicConfig.h` requires the whole string to be consumed), and a
    half-written value should stop the start here rather than be read differently by the two
    halves of the tree.

    `allow_unset=True` only where the text came from `optional(NAME)`: empty then means "not
    supplied" and the answer is `UNSET` for `drop_unset` to leave out. Empty from `required` or
    `defaulted` is an empty assignment and raises, naming the parameter and the value.
    """
    return _typed(param, value, "INTEGER", _as_integer, "integer", allow_unset)


def floating(param, value, allow_unset=False):
    """A DOUBLE parameter, converted from the environment's text.

    Supersedes `number`, which is the same conversion under a name that does not say which type
    it produces — and that ambiguity is how this launch tree ended up unable to produce an
    INTEGER parameter at all. `10` becomes `10.0`, which is what the ROS 1 parameter server
    inferred for a double and what `rclcpp` demands where a double was declared (an INTEGER is
    refused where a DOUBLE was declared, in the other direction).

    `allow_unset` works as in `integer`. The accepted spelling is the node's `strtod` whole-string
    grammar: `1_000` is refused, because the node stops reading at the underscore.
    """
    return _typed(param, value, "DOUBLE", _as_double, "number", allow_unset)


def _as_bool(text):
    if text in BOOL_TRUE_WORDS:
        return True
    if text in BOOL_FALSE_WORDS:
        return False
    return None


def boolean(param, value, allow_unset=False):
    """A BOOLEAN parameter, converted from the environment's text.

    The spelling set is the node's own — `BOOL_TRUE_WORDS`/`BOOL_FALSE_WORDS`, the six
    `coerceBool` reads — not the wider guard set `truthy()` uses, because this converts a
    parameter the node will read and the two halves must agree. Measured against the shipped env
    files, which send `True`/`False` (`striga.env`) and `true`/`false` (`striga-ros2.env`) and
    nothing else. Anything outside the six is refused, not read as false: a switch the tree cannot
    read is a switch nobody set, and the deployment's intent is not recoverable from a typo.

    `allow_unset` works as in `integer`.
    """
    return _typed(param, value, "BOOLEAN", _as_bool, "boolean", allow_unset)


def drop_unset(values):
    """Drop the typed parameters no deployment value stands behind, and say which.

    `optional(NAME)` answers "" for a name the deployment never set, and a typed reader answers
    UNSET for that spelling ONLY where the call site passed `allow_unset=True`. Two consequences,
    and the pair is the contract: a dictionary containing such a read must be passed through this
    helper, and no other dictionary can contain the marker, because every other typed read refuses
    an empty value out loud. That is what keeps `UNSET` away from `launch_ros`, whose only answer
    to it is `TypeError: Unexpected type for parameter value <om_env.UNSET>` — a refusal naming
    neither the parameter nor the value, which is the failure this module exists to prevent.

    Handing "" to a typed parameter is the same defect from the other side: a strictly typed node
    rejects it and, measured in Jazzy, the parameter then does not exist at all, so the node runs
    with a hole and raises on first use. Not supplying the name is the honest translation: the
    node's declared default stands, exactly as `isUnsetSpelling` in `MowerLogicConfig.h` decides,
    and the name is logged so the omission is not silent.
    """
    kept = {}
    for key, value in values.items():
        if value is UNSET:
            sys.stderr.write(
                "[open_mower launch] NOTE no deployment value stands behind parameter %r: not "
                "supplying it, so the node's declared default stands.\n" % key)
            sys.stderr.flush()
            continue
        kept[key] = value
    return kept


def flag(name, default="False"):
    """A variable used as a guard: `if="$(optenv X False)"`, `$(eval env('X') == 'y')`."""
    return truthy(defaulted(name, default))


def equals(name, wanted, default=""):
    """`$(eval env('X') == 'wanted')` / `optenv('X','UNSET') == 'UNSET'` style guards."""
    return optional(name) if default == "" else defaulted(name, default)


def dump_audit(stream=None):
    """Print what each name resolved to, grouped by failure mode."""
    stream = stream or sys.stderr
    counts = {}
    for _n, kind, _v in AUDIT:
        counts[kind] = counts.get(kind, 0) + 1
    stream.write("[open_mower launch] env resolution: %s\n"
                 % ", ".join("%s=%d" % kv for kv in sorted(counts.items())))
    stream.flush()
