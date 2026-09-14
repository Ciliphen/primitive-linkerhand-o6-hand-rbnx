# SPDX-License-Identifier: Apache-2.0
"""linkerhand_o6_rbnx — LinkerHand O6 dexterous hand primitive.

See main.py for the full lifecycle implementation. Per-package init is
intentionally empty — re-exporting `hand_ctl` here would make
`python3 -m hand_ctl.main` import main.py twice (once as hand_ctl.main while
resolving the package, once as __main__), running the lifecycle twice.
robonix_api auto-bootstraps codegen paths from the importer's stack frame.
"""
