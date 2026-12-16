"""Plot raw log 42 response; does not replay motor forces or power."""
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from pymavlink import mavutil

root = Path(__file__).resolve().parents[2]
m = mavutil.mavlink_connection(str(root / "logs/00000042.BIN"))
data = {k: [] for k in ["QTUN", "ATT", "RATE"]}
while True:
    msg = m.recv_match(type=list(data))
    if msg is None:
        break
    if 106 <= msg.TimeUS/1e6 <= 131:
        data[msg.get_type()].append(msg.to_dict())
fig, ax = plt.subplots(4, 1, figsize=(10, 10), sharex=True)
for i, (kind, fields, ylabel) in enumerate([
        ("QTUN", ["DAlt", "Alt"], "Altitude (m)"),
        ("QTUN", ["DCRt", "CRt"], "Climb rate (m/s)"),
        ("RATE", ["YDes", "Y"], "Yaw rate (deg/s)"),
        ("ATT", ["Roll", "Pitch"], "Attitude (deg)")]):
    for f in fields:
        ax[i].plot([r["TimeUS"]/1e6 for r in data[kind]], [r[f] for r in data[kind]], label=f)
    ax[i].axvline(122.359, color="purple", linestyle=":", label="Thrust-loss warning")
    ax[i].axvline(130.550, color="red", linestyle="--", label="Ground contact")
    ax[i].set_ylabel(ylabel)
    ax[i].grid(alpha=.25)
    ax[i].legend(fontsize=8, ncol=2)
ax[0].set_title("Log 42 | M5 failed: climb to 10 m, yaw acceleration, loss of height")
ax[-1].set_xlabel("Time since boot (s)")
fig.tight_layout()
fig.savefig(root / "docs/motor_failure/figures/log42_yaw_response.png", dpi=160)
