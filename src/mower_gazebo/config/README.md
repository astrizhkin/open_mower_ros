# config/ — placeholder (M1)

The topic bridge table (`config/bridge.yaml`, PLAN-v2 D-3: every ROS↔gz pair in the product
profile as structured data) lands with **M3**, together with the per-sensor zone/FOV/rate
parameters (54x42 zones full-res default, ST DS14879 rev 9 — PLAN-v2 §6). The directory
exists in M1 because the package's `install(DIRECTORY ...)` rule needs its subject present —
an install rule that quietly no-ops on a missing directory is how an asset stops shipping
without any gate noticing.
