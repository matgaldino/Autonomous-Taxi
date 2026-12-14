import yaml
import numpy as np
import matplotlib.pyplot as plt
from pathlib import Path

file = Path.home() / "gps_dynamic_test_2.yaml"

with open(file) as f:
    data = [
        d for d in yaml.safe_load_all(f)
        if d and d.get("status", {}).get("status", -1) >= 0
        and np.isfinite(d.get("latitude", np.nan))
        and np.isfinite(d.get("longitude", np.nan))
    ]

lat = np.array([d["latitude"] for d in data])
lon = np.array([d["longitude"] for d in data])

t = np.array([
    d["header"]["stamp"]["sec"]
    + d["header"]["stamp"]["nanosec"] * 1e-9
    for d in data
])

t -= t[0]

# Average position during initial and final stationary periods
start = t <= 30
end = t >= t[-1] - 30

lat0 = np.mean(lat[start])
lon0 = np.mean(lon[start])

# Convert geographic coordinates to local meters
R = 6371000

x = R * np.radians(lon - lon0) * np.cos(np.radians(lat0))
y = R * np.radians(lat - lat0)

xf = np.mean(x[end])
yf = np.mean(y[end])

distance = np.hypot(xf, yf)

print(f"Valid samples: {len(data)}")
print(f"Duration: {t[-1]:.1f} s")
print(f"Measured displacement: {distance:.2f} m")
print(f"Reference distance: 26.00 m")
print(f"Absolute distance error: {abs(distance - 26.00):.2f} m")

plt.figure(figsize=(9, 7))

plt.plot(x, y, "g.-", label="GPS trajectory")
plt.scatter(0, 0, color="blue", s=100, label="Start")
plt.scatter(xf, yf, color="red", s=100, label="End")

plt.xlabel("East (m)")
plt.ylabel("North (m)")
plt.title("GPS Dynamic Test")
plt.axis("equal")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.savefig(Path.home() / "gps_dynamic_test_2.png", dpi=150)
plt.show()