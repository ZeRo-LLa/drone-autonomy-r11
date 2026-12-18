import csv
import glob
import matplotlib.pyplot as plt

files = sorted(glob.glob("/home/illia/gz_ws/mission_v*.csv"))
speeds, distances, durations = [], [], []

for fn in files:
    with open(fn, "r") as f:
        reader = csv.DictReader(f)
        for row in reader:
            speeds.append(float(row["max_speed"]))
            distances.append(float(row["total_dist_m"]))
            durations.append(float(row["duration_s"]))

# Сортуємо за швидкістю
data = sorted(zip(speeds, distances, durations))
speeds = [d[0] for d in data]
distances = [d[1] for d in data]
durations = [d[2] for d in data]

fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10, 4.2))

# Графік 1: Тривалість місії
ax1.plot(speeds, durations, marker="o", linewidth=2.2, markersize=8, color="#1f77b4")
ax1.set_title("Тривалість місії залежно від max_speed")
ax1.set_xlabel("Максимальна швидкість, м/с")
ax1.set_ylabel("Час виконання, с")
ax1.set_xticks(speeds)
ax1.grid(True, linestyle="--", alpha=0.6)
for x, y in zip(speeds, durations):
    ax1.annotate(f"{y:.1f} с", (x, y), textcoords="offset points", xytext=(0, 8), ha="center")

# Графік 2: Пройдена дистанція
ax2.plot(speeds, distances, marker="s", linewidth=2.2, markersize=8, color="#d62728")
ax2.set_title("Пройдена дистанція залежно від max_speed")
ax2.set_xlabel("Максимальна швидкість, м/с")
ax2.set_ylabel("Довжина шляху, м")
ax2.set_xticks(speeds)
ax2.grid(True, linestyle="--", alpha=0.6)
for x, y in zip(speeds, distances):
    ax2.annotate(f"{y:.3f} м", (x, y), textcoords="offset points", xytext=(0, 8), ha="center")

plt.tight_layout()
out_path = "/home/illia/gz_ws/mission_results.png"
plt.savefig(out_path, dpi=200)
print(f"Графіки збережено у {out_path}")
