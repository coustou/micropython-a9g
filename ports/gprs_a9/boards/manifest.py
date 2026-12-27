freeze("$(PORT_DIR)/modules")
# Frozen GPS-tracker firmware module (from project's micropython/ dir).
# config_local.py carries the device secret; it is frozen into the binary
# (the binary stays out of git alongside the other build artifacts).
freeze("$(PORT_DIR)/frozen", ("tracker.py", "config.py", "config_local.py", "identcalc.py"))
freeze("$(MPY_DIR)/tools", ("upip.py", "upip_utarfile.py"))
freeze("$(MPY_DIR)/ports/esp8266/modules", "ntptime.py")
include("$(MPY_DIR)/extmod/uasyncio/manifest.py")
