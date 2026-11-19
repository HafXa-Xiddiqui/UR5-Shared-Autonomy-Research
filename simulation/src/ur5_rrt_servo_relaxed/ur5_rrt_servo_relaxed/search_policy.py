"""Pure Python bounded OMPL candidate search policy (MOCK ONLY).

Planning alternatives are stochastic; never weaken collision, TCP, or
escape-first checks simply because the first four samples failed.
"""

MAX_SEARCH_ATTEMPTS = 20
MIN_SEARCH_ATTEMPTS = 6
REQUIRED_ELIGIBLE = 2
MAX_GOOD_CANDIDATES = 2
MAX_ABSOLUTE_PATH_LENGTH_RAD = 6.5


def planning_modes(constrained_only=False, prefer_joint_only=False):
    if constrained_only:
        return ('TCP-constrained',)
    if prefer_joint_only:
        return ('joint-space + independent TCP validation',)
    return ('joint-space + independent TCP validation', 'TCP-constrained')


def should_stop_search(attempts_done, eligible_count):
    """Use a second acceptable path when possible; bounded fail-closed."""
    return (attempts_done >= MIN_SEARCH_ATTEMPTS and
            eligible_count >= REQUIRED_ELIGIBLE)
