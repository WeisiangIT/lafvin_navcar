import sys
import time
import json
import base64
import urllib.request

IMAGE_PATH = sys.argv[1]

with open(IMAGE_PATH, "rb") as f:
    img_b64 = base64.b64encode(f.read()).decode("utf-8")

prompt = (
    "You are the vision supervisor for a sidewalk rover in Singapore. "
    "Inspect this camera frame and output ONLY valid JSON with these exact keys:\n"
    '- "scene": "concrete_walkway" | "crosswalk_approach" | "park_entrance" | "other"\n'
    '- "signal": "red" | "green" | "none"\n'
    '- "countdown_sec": integer or null if no digits are visible\n'
    '- "crosswalk_clear": true or false\n'
    '- "suggested_mode": "CONCRETE" | "CROSSWALK" | "STOP"'
)

payload = {
    "model": "qwen3.5:2b",
    "think": False,
    "stream": False,
    "format": "json",
    "keep_alive": -1,
    "options": {
        "num_ctx": 2048,
        "temperature": 0.0
    },
    "messages": [
        {
            "role": "user",
            "content": prompt,
            "images": [img_b64]
        }
    ]
}

t0 = time.perf_counter()
req = urllib.request.Request(
    "http://127.0.0.1:11434/api/chat",
    data=json.dumps(payload).encode("utf-8"),
    headers={"Content-Type": "application/json"}
)

with urllib.request.urlopen(req, timeout=30) as resp:
    result = json.loads(resp.read().decode("utf-8"))

elapsed_ms = (time.perf_counter() - t0) * 1000
status_text = result["message"]["content"]

print(f"\n=== {IMAGE_PATH} ({elapsed_ms:.1f} ms) ===")
print(json.dumps(json.loads(status_text), indent=2))
