import json
with open("d:/N7SIX/Software/Quansheng/UV-K10Series_ApeX-Edition_v7.6.0/CMakePresets.json") as f:
    data = json.load(f)
print("Valid JSON")
print("Configure presets:", [p["name"] for p in data["configurePresets"]])
print("Build presets:", [p["name"] for p in data["buildPresets"]])