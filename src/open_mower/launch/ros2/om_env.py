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
import os
import sys

#: (name, kind, value) for every environment read this process has made.
AUDIT = []

TRUE_WORDS = ("true", "True", "TRUE", "1")

#: `$(find open_mower)` has no twin until `open_mower` is an ament package: the share
#: directory does not exist yet. Resolving it from this file's position is honest — it
#: points at the tree being launched, which is what "as this repo ships it" means — and it
#: is the one place to change when the package is installed properly.
OPEN_MOWER_DIR = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
PARAMS_DIR = os.path.join(OPEN_MOWER_DIR, "params")
LAUNCH_DIR = os.path.join(OPEN_MOWER_DIR, "launch", "ros2")
RVIZ_DIR = os.path.join(OPEN_MOWER_DIR, "rviz")


class MissingEnvironment(Exception):
    """A variable roslaunch would have aborted on is unset."""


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


def number(name, value):
    """Convert an environment string to a numeric launch parameter.

    roslaunch substituted text and let the parameter server infer the type. ROS 2
    parameters are typed, so an env value handed straight to a `double` parameter arrives
    as a string and the node rejects it far from here. Converting at the substitution
    point keeps the failure in the launch, next to the name that caused it.
    """
    try:
        return float(str(value).strip())
    except ValueError:
        AUDIT.append((name, "not-a-number", value))
        raise MissingEnvironment(
            "%s is set to %r, which is not a number. roslaunch would have coerced the text "
            "when the parameter server inferred its type; ROS 2 parameters are typed, so "
            "passing it through would make the node refuse to start somewhere much harder to "
            "see. Fix the value, not the launch." % (name, value))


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
