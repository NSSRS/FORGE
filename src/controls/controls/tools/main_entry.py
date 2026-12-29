"""Legacy launch spelling normalization; every entry opens the primary Main 3."""
import sys


def normalize_main_arguments(argv=None):
    arguments = list(sys.argv[1:] if argv is None else argv)
    legacy_welder = "--main-2" in arguments
    if legacy_welder:
        print("Main 2 is archived; using Main 3's simulated welding workflow.", file=sys.stderr)
    arguments = [value for value in arguments if value not in ("--main-2", "--main-3")]
    if legacy_welder:
        # Keep the archived simulation-only entry incapable of physical motion.
        arguments = [*arguments, "--welder", "simulated"]
    return arguments
