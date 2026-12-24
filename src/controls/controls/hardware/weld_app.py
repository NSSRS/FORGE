"""Compatibility import for the renamed FORGE Main Program."""
import sys
from . import main_app

# Preserve module identity for older imports, monkeypatches and launch integrations.
sys.modules[__name__] = main_app
