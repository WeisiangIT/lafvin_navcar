import time
import json
import base64
import statistics
import urllib.request
import cv2

IMAGE_PATHS = [
    "/home/wei_siang/rover_ws/test_images/red_light.png",
    "/home/wei_siang/rover_ws/test_images/green_light.png",
]
NUM_RUNS = 100
URL = "http://127.0.0.1:11434/api/chat"

encoded_images = []
for path in IMAGE_PATHS:
    img = cv2.imread(path)
    img_small = cv2.resize(img, (320, 240))
    _, buf = cv2.imencode(".jpg", img_small, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
    encoded_images.append(base64.b64encode(buf.tobytes()).decode("utf-8"))

prompt = (
    'Singapore sidewalk rover vision. Output ONLY compact JSON:\n'
    '{"s":"walkway"|"crosswalk"|"park"|"other",'
    '"l":"red"|"green"|"none",'
    '"t":int_or_null,'
    '"c":bool_path_clear}'
)

def query_once(img_b64: str):
    payload = {
        "model": "qwen3.5:2b",
        "think": False,
        "stream": False,
        "format": "json",
        "keep_alive": -1,
        "options": {"num_ctx": 512, "num_predict": 45, "temperature": 0.0},
        "messages": [{"role": "user", "content": prompt, "images": [img_b64]}],
    }
    t0 = time.perf_counter()
    req = urllib.request.Request(
        URL,
        data=json.dumps(payload).encode("utf-8"),
        headers={"Content-Type": "application/json"},
    )
    with urllib.request.urlopen(req, timeout=30) as resp:
        content = json.loads(resp.read().decode("utf-8"))["message"]["content"]
    return (time.perf_counter() - t0) * 1000.0, content

warmup_ms, sample_red = query_once(encoded_images[0])
_, sample_green = query_once(encoded_images[1])
print(f"Sample red output:   {sample_red}")
print(f"Sample green output: {sample_green}\n")

latencies = []
for i in range(NUM_RUNS):
    ms, _ = query_once(encoded_images[i % 2])
    latencies.append(ms)

print(f"=== Compact JSON 100-Run Latency (320x240 JPEG) ===")
print(f"Lowest:         {min(latencies):.2f} ms")
print(f"Average:        {statistics.mean(latencies):.2f} ms")
print(f"P95 (95th pct): {sorted(latencies)[94]:.2f} ms")
print(f"Longest:        {max(latencies):.2f} ms")
