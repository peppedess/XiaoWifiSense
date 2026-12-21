import json
import sys

version = sys.argv[1] if len(sys.argv) > 1 else "dev"
manifest = {
    "name": "XIAO WiFi Sense",
    "version": version,
    "new_install_prompt_erase": True,
    "builds": [
        {
            "chipFamily": "ESP32-S3",
            "parts": [{"path": "wifisense-merged.bin", "offset": 0}],
        }
    ],
}
print(json.dumps(manifest, indent=2))
