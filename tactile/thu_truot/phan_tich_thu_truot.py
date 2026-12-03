"""Phan tich log cua mot lan thu truot (tactile_slip_detection.py --log <thu muc>).

Dung: python3 phan_tich_thu_truot.py <thu muc log>
Ghi ra trong thu muc do: tom_tat.txt, ket_qua.png, ket_qua.pdf

Pha (phim bam trong luc thu): 1 GIU_YEN, 2 VAN_XOAY, 3 KEO_CHAM, 4 THA_TAY.
- Bao nham  = lan bao truot BAT DAU trong pha giu yen.
- Phat hien = pha van/keo co it nhat mot lan bao truot bat dau trong pha do.
- Thoi gian bao = tu luc bam phim pha toi luc bao (gom ca thoi gian nguoi bam phim roi moi thao tac -> can tren).
"""
import csv
import os
import sys

import numpy as np

TEN_PHA = {"GIU_YEN": "giữ yên", "VAN_XOAY": "vặn", "KEO_CHAM": "kéo", "THA_TAY": "thả tay", "-": "chưa chọn pha"}
MAU_PHA = {"GIU_YEN": "#d9f2d9", "VAN_XOAY": "#ffe0b3", "KEO_CHAM": "#ffd1d1", "THA_TAY": "#e0e0ff"}
SCORE_ON, SCORE_OFF = 0.6, 0.3


def doc_log(path):
    rows = []
    with open(path, encoding="utf-8") as f:
        for r in csv.DictReader(f):
            if r["status"].startswith(("SNAP", "KEY")):
                continue
            rows.append(r)
    if not rows:
        raise SystemExit("log.csv rong")
    num = lambda k: np.array([float(r[k]) for r in rows])
    return dict(t=num("t"), score=num("score"), tr=num("translation_px"), rot=num("rotation_deg"),
                drift=num("drift_px"), alive=num("pts_alive"), total=num("pts_total"),
                slip=num("is_slip").astype(bool), status=np.array([r["status"] for r in rows]),
                phase=np.array([r["phase"] for r in rows]))


def doan_pha(phase, t):
    """Danh sach (ten, chi so dau, chi so cuoi) cac doan lien tiep cung pha."""
    seg, a = [], 0
    for i in range(1, len(phase) + 1):
        if i == len(phase) or phase[i] != phase[a]:
            seg.append((phase[a], a, i - 1))
            a = i
    return seg


def main():
    d = sys.argv[1] if len(sys.argv) > 1 else "."
    L = doc_log(os.path.join(d, "log.csv"))
    t, n = L["t"], len(L["t"])
    dur = t[-1] - t[0]
    fps = (n - 1) / dur if dur > 0 else float("nan")
    active = L["status"] != "WAIT_FOR_CLAMP"
    rising = np.flatnonzero(L["slip"] & ~np.r_[False, L["slip"][:-1]])
    seg = doan_pha(L["phase"], t)

    out = []
    p = out.append
    p(f"Thu muc: {os.path.abspath(d)}")
    p(f"Thoi gian ghi {dur:.1f} s, {n} frame, {fps:.1f} frame/s")
    if active.any():
        p(f"Marker theo doi (sau khi chot tham chieu): it nhat {int(L['alive'][active].min())}, "
          f"trung vi {int(np.median(L['alive'][active]))} / {int(L['total'][active].max())}")
    p(f"So lan bao truot: {len(rising)}")
    p("")
    p(f"{'pha':<10}{'bat dau':>9}{'dai (s)':>9}{'so lan bao':>12}{'diem max':>10}{'bao sau (s)':>13}")
    giu, nham, chuyen, bat = 0.0, 0, 0, 0
    lat = {"VAN_XOAY": [], "KEO_CHAM": []}
    giu_score = []
    for name, a, b in seg:
        ev = [i for i in rising if a <= i <= b]
        smax = float(L["score"][a:b + 1].max())
        first = f"{t[ev[0]] - t[a]:.2f}" if ev else "-"
        p(f"{TEN_PHA.get(name, name):<10}{t[a]:>9.1f}{t[b] - t[a]:>9.1f}{len(ev):>12}{smax:>10.2f}{first:>13}")
        if name == "GIU_YEN":
            giu += t[b] - t[a]
            nham += len(ev)
            ok = active[a:b + 1]
            if ok.any():
                giu_score.append(float(L["score"][a:b + 1][ok].max()))
        elif name in lat:
            chuyen += 1
            bat += bool(ev)
            if ev:
                lat[name].append(t[ev[0]] - t[a])
    p("")
    p(f"Giu yen: tong {giu:.1f} s, {nham} lan bao nham"
      + (f", diem truot lon nhat {max(giu_score):.2f} (nguong bat {SCORE_ON})" if giu_score else ""))
    p(f"Van/keo: phat hien {bat}/{chuyen} pha"
      + "".join(f"; {TEN_PHA[k]} {', '.join(f'{x:.2f}' for x in v)} s" for k, v in lat.items() if v))
    ngoai = [i for i in rising if L["phase"][i] not in ("GIU_YEN", "VAN_XOAY", "KEO_CHAM")]
    if ngoai:
        p(f"Bao truot trong pha khac (tha tay / chua chon pha): {len(ngoai)} lan, tai "
          + ", ".join(f"{t[i]:.1f} s" for i in ngoai))
    txt = "\n".join(out)
    print(txt)
    open(os.path.join(d, "tom_tat.txt"), "w", encoding="utf-8").write(txt + "\n")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(4, 1, figsize=(10, 9), sharex=True)
    for name, a, b in seg:
        if name in MAU_PHA:
            for x in ax:
                x.axvspan(t[a], t[b], color=MAU_PHA[name], lw=0)
    ax[0].plot(t, L["score"], color="k", lw=1)
    ax[0].axhline(SCORE_ON, color="r", ls="--", lw=0.8)
    ax[0].axhline(SCORE_OFF, color="gray", ls=":", lw=0.8)
    for i in rising:
        ax[0].axvline(t[i], color="r", lw=1)
    ax[0].set_ylabel("điểm trượt")
    ax[0].set_ylim(0, 1.05)
    ax[1].plot(t, L["tr"], lw=1, label="tịnh tiến (cửa sổ)")
    ax[1].plot(t, L["drift"], lw=1, label="tích luỹ")
    ax[1].set_ylabel("pixel")
    ax[1].legend(loc="upper right", fontsize=8)
    ax[2].plot(t, L["rot"], lw=1, color="tab:purple")
    ax[2].set_ylabel("góc xoay (°)")
    ax[3].plot(t, L["alive"], lw=1, color="tab:green")
    ax[3].set_ylabel("marker")
    ax[3].set_xlabel("thời gian (s)")
    from matplotlib.patches import Patch
    ax[0].legend(handles=[Patch(color=c, label=TEN_PHA[k]) for k, c in MAU_PHA.items()],
                 loc="upper left", fontsize=8, ncol=4)
    fig.tight_layout()
    for ext in ("png", "pdf"):
        fig.savefig(os.path.join(d, f"ket_qua.{ext}"), dpi=150)
    print(f"Da luu tom_tat.txt, ket_qua.png, ket_qua.pdf trong {d}")


if __name__ == "__main__":
    main()
