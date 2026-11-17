"""Draw the benchmark results as SVG line charts (no plotting library needed).

    python charts.py        # reads ../daa_results/*.csv, writes ../daa_results/*.svg
"""

import csv
import os

RESULTS = os.path.join(os.path.dirname(__file__), "..", "daa_results")
W, H, LEFT, RIGHT, TOP, BOTTOM = 560, 320, 64, 20, 44, 46


def line_chart(title, x_label, y_label, points, color="#2a78d6"):
    """points: [(x, y), ...] -> SVG text. The x values are spaced evenly."""
    y_max = max(y for _, y in points) * 1.15

    def sx(k):
        return LEFT + (W - LEFT - RIGHT) * k / (len(points) - 1)

    def sy(y):
        return H - BOTTOM - (H - TOP - BOTTOM) * y / y_max

    out = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" font-family="Segoe UI, Arial" font-size="12">',
           f'<rect width="{W}" height="{H}" fill="white"/>',
           f'<text x="{LEFT}" y="22" font-size="15" font-weight="600">{title}</text>']
    for k in range(5):                                   # horizontal grid lines and y labels
        value = y_max * k / 4
        out.append(f'<line x1="{LEFT}" x2="{W - RIGHT}" y1="{sy(value):.1f}" y2="{sy(value):.1f}" stroke="#e3e6ea"/>')
        out.append(f'<text x="{LEFT - 8}" y="{sy(value) + 4:.1f}" text-anchor="end" fill="#555">{value:.2f}</text>')
    for k, (x, y) in enumerate(points):
        out.append(f'<text x="{sx(k):.1f}" y="{H - BOTTOM + 18}" text-anchor="middle" fill="#555">{x}</text>')
        out.append(f'<circle cx="{sx(k):.1f}" cy="{sy(y):.1f}" r="4" fill="{color}"/>')
    path = " ".join(f"{sx(k):.1f},{sy(y):.1f}" for k, (_, y) in enumerate(points))
    out.append(f'<polyline points="{path}" fill="none" stroke="{color}" stroke-width="2.5"/>')
    out.append(f'<text x="{(LEFT + W - RIGHT) / 2}" y="{H - 8}" text-anchor="middle" fill="#333">{x_label}</text>')
    middle = (TOP + H - BOTTOM) / 2
    out.append(f'<text x="14" y="{middle}" text-anchor="middle" fill="#333" transform="rotate(-90 14 {middle})">{y_label}</text>')
    return "\n".join(out + ["</svg>"])


def main():
    sweeps = [("grid", "grid_size", "Grid side (cells)"), ("robots", "robots", "Robots"),
              ("tasks", "initial_tasks", "Initial tasks")]
    for name, key, x_label in sweeps:
        with open(os.path.join(RESULTS, f"{name}.csv"), newline="") as handle:
            points = [(int(row[key]), float(row["mean_runtime_seconds"])) for row in csv.DictReader(handle)]
        svg = line_chart(f"Runtime vs {x_label.lower()}", x_label, "Seconds per 200-turn run", points)
        with open(os.path.join(RESULTS, f"{name}.svg"), "w", encoding="utf-8") as handle:
            handle.write(svg)
        print("wrote", f"{name}.svg")


if __name__ == "__main__":
    main()
