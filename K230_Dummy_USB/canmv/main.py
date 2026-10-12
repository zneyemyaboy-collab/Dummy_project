"""Compatibility launcher; start() is idempotent when boot.py already ran."""

import dummy_controller


dummy_controller.start()
