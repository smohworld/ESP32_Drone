"""드론 비행 로그 분석 (PID / 트림 조정용)

사용법:
    python analyze_log.py flight_log.csv            # 모든 비행 요약 + 마지막 비행 그래프
    python analyze_log.py flight_log.csv --flight 2 # 2번째 비행 그래프
    python analyze_log.py flight_log.csv --no-show  # 창 띄우지 않고 PNG만 저장

로그 항목:
    time_s, throttle, trim_roll, trim_pitch, target_roll, target_pitch,
    roll, pitch, rate_x, rate_y, p_roll, i_roll, d_roll, p_pitch, i_pitch, d_pitch,
    motor_a~d
"""
import argparse
import csv
import os
import sys

import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager

# 설치된 한글 폰트 하나 고르기 (Windows: 맑은 고딕)
_installed = {f.name for f in font_manager.fontManager.ttflist}
for _name in ("Malgun Gothic", "AppleGothic", "NanumGothic"):
    if _name in _installed:
        plt.rcParams["font.family"] = _name
        break
plt.rcParams["axes.unicode_minus"] = False

MOTORS = ["motor_a", "motor_b", "motor_c", "motor_d"]
AIRBORNE_THR = 300      # 이 스로틀 이상을 "떠 있음"으로 봄 (배터리에 따라 320~450에서 뜸)
I_LIMIT = 60.0


def load(path):
    with open(path, newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        sys.exit("로그가 비어 있습니다. (전원을 껐다 켰거나, 비행 전에 다운로드했을 때)")
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0].keys()}


def split_flights(d, gap=0.5):
    """시간 간격이 gap초 넘게 벌어지면 다른 비행으로 나눔"""
    t = d["time_s"]
    cuts = np.where(np.diff(t) > gap)[0] + 1
    b = np.concatenate([[0], cuts, [len(t)]])
    return [(b[i], b[i + 1]) for i in range(len(b) - 1)]


def part(d, a, b):
    out = {k: v[a:b] for k, v in d.items()}
    out["time_s"] = out["time_s"] - out["time_s"][0]
    return out


def axis_report(d, air, name):
    """한 축(롤/피치)의 조정 정보를 출력하고, 권장 사항 목록을 돌려줌"""
    tips = []
    tgt, ang = d[f"target_{name}"][air], d[name][air]
    trim_key = f"trim_{name}"
    trim = d[trim_key][air] if trim_key in d else tgt
    hands_off = np.isclose(tgt, trim)          # WASD 안 누른 구간
    err = (tgt - ang)[hands_off] if hands_off.any() else tgt - ang
    i = d[f"i_{name}"][air]
    rate = d["rate_x" if name == "roll" else "rate_y"][air]

    # 마지막 0.5초 동안 I가 얼마나 변했나 (계속 쌓이는 중인지)
    n_tail = min(50, len(i))
    i_slope = (i[-1] - i[-n_tail]) / (n_tail / 100.0) if n_tail > 1 else 0.0

    print(f"  [{name:5s}] 트림 {trim[-1]:+.1f}° | 평균 오차(목표-실제) {np.mean(err):+.2f}° | "
          f"흔들림 {np.std(ang):.2f}° | 각속도 흔들림 {np.std(rate):.0f}°/s")
    print(f"          I항 마지막 {i[-1]:+.1f} (한계 ±{I_LIMIT:.0f}), 마지막 0.5초 변화 {i_slope:+.1f}/초")

    if abs(np.mean(err)) > 0.5 and np.sign(i_slope) == np.sign(np.mean(err)) and abs(i_slope) > 5:
        tips.append(f"{name}: 오차가 남은 채 I가 아직 쌓이는 중 → 비행이 짧았거나 Ki를 조금 올려도 됨")
    elif abs(np.mean(err)) > 0.8:
        tips.append(f"{name}: 목표(트림)를 평균 {np.mean(err):+.1f}° 못 따라감 → Ki↑ 고려")
    if abs(i[-1]) > 0.8 * I_LIMIT:
        tips.append(f"{name}: I가 한계 근처 → 기체 쏠림이 큼 (모터/프롭/무게중심 점검) 또는 트림을 그쪽으로 더")
    if np.std(rate) > 60:
        tips.append(f"{name}: 각속도가 많이 출렁임 → 빠른 떨림이면 Kd↓, 그래도 떨리면 Kp↓")
    if np.std(ang) > 2.0 and np.std(rate) < 40:
        tips.append(f"{name}: 각도가 크고 느리게 출렁임 → Ki↓ 또는 Kp↑")
    return tips


TRIM_STEP = 0.2        # 웹페이지 트림 키 한 번 = 0.2°
TRIM_MAX_CHANGE = 1.0  # 한 번에 추천하는 최대 변화 (너무 크게 바뀌지 않게)


def trim_advice(d, air):
    """비행 중 WASD로 평균 얼마나 기울였는지 = 트림이 그만큼 모자랐다는 뜻 → 추천 트림 계산"""
    if "trim_roll" not in d:
        return
    calm = air & (np.abs(d["roll"]) < 15) & (np.abs(d["pitch"]) < 15)   # 충돌 순간 제외
    if calm.sum() < 100:
        return
    keys = {"roll": ("→", "←", "D", "A"), "pitch": ("T", "G", "W", "S")}
    print("  [트림 추천] (비행 중 누른 WASD를 평균내서 계산)")
    for name in ("roll", "pitch"):
        trim = d[f"trim_{name}"][calm]
        push = (d[f"target_{name}"] - d[f"trim_{name}"])[calm]   # 사람이 키로 더 기울인 각도
        mean_push = float(np.mean(push))
        pressed = float(np.mean(push != 0)) * 100
        change = float(np.clip(mean_push, -TRIM_MAX_CHANGE, TRIM_MAX_CHANGE))
        n = int(round(change / TRIM_STEP))
        now = float(trim[-1])
        new = now + n * TRIM_STEP
        up, dn, kup, kdn = keys[name]
        if n == 0:
            print(f"    {name:5s}: 지금 {now:+.1f}° 그대로 (키 누른 시간 {pressed:.0f}%, 평균 {mean_push:+.2f}°)")
        else:
            key = up if n > 0 else dn
            why = kup if n > 0 else kdn
            print(f"    {name:5s}: {now:+.1f}° → {new:+.1f}°  ({key} {abs(n)}번)  "
                  f"← {why}를 평균 {abs(mean_push):.2f}°만큼 눌러서 잡았음 (누른 시간 {pressed:.0f}%)")


def summary(d, label):
    t, thr = d["time_s"], d["throttle"]
    air = thr >= AIRBORNE_THR
    print(f"\n== {label} == 길이 {t[-1]:.1f}초, 최대 스로틀 {thr.max():.0f}, "
          f"떠 있던 시간(스로틀≥{AIRBORNE_THR}) {air.sum() / 100:.1f}초")
    if air.sum() < 50:
        print("  떠 있던 시간이 0.5초 미만이라 분석 생략")
        return
    tips = axis_report(d, air, "roll") + axis_report(d, air, "pitch")
    trim_advice(d, air)

    if "alt" in d:
        alt, tgt, vz = d["alt"][air], d["alt_target"][air], d["vz"][air]
        hold = tgt > -50
        print(f"  [높이] 최고 {alt.max():.2f} m | 높이 유지 {hold.sum() / 100:.1f}초", end="")
        if hold.sum() > 50:
            e = (tgt - alt)[hold]
            print(f" | 목표와 차이 평균 {np.mean(e):+.2f} m, 흔들림 {np.std(alt[hold]):.2f} m, 속도 흔들림 {np.std(vz[hold]):.2f} m/s")
            if np.std(alt[hold]) > 0.25:
                tips.append("높이: 많이 오르내림 → 높이 Kp↓ 또는 Kd↑ (drone_control.cpp pidAlt)")
            if abs(np.mean(e)) > 0.2:
                tips.append("높이: 목표보다 계속 높거나 낮음 → 높이 Ki↑")
        else:
            print()

    m = np.array([d[k][air].mean() for k in MOTORS])
    print("  모터 평균: " + "  ".join(f"{n}={v:.0f}({v - m.mean():+.0f})" for n, v in zip("ABCD", m)))
    if (np.max([d[k] for k in MOTORS], axis=0) >= 1000).any():
        tips.append("모터가 최대(1000)에 닿은 순간이 있음 → 충돌/큰 기울기 확인")

    if tips:
        print("  ▶ 참고:")
        for s in tips:
            print("    - " + s)
    else:
        print("  ▶ 특이사항 없음")


def plot(d, title, png):
    t = d["time_s"]
    has_alt = "alt" in d
    fig, ax = plt.subplots(7 if has_alt else 6, 1, figsize=(12, 17 if has_alt else 15), sharex=True)
    fig.suptitle(title)

    ax[0].plot(t, d["throttle"], color="k")
    ax[0].axhline(AIRBORNE_THR, color="#ccc", ls="--", lw=0.8)
    ax[0].set_ylabel("스로틀")

    for i, name in ((1, "roll"), (2, "pitch")):
        if f"trim_{name}" in d:
            ax[i].plot(t, d[f"trim_{name}"], ":", color="tab:green", label="트림")
        ax[i].plot(t, d[f"target_{name}"], "--", color="gray", label="목표(트림+키)")
        ax[i].plot(t, d[name], label="실제")
        ax[i].axhline(0, color="#ddd", lw=0.8)
        ax[i].set_ylabel(f"{name} (°)")
        ax[i].legend(loc="upper right", ncol=3)

    for i, name in ((3, "roll"), (4, "pitch")):
        ax[i].plot(t, d[f"p_{name}"], label="P", alpha=0.8)
        ax[i].plot(t, d[f"i_{name}"], label="I", lw=2)
        if f"d_{name}" in d:
            ax[i].plot(t, d[f"d_{name}"], label="D", alpha=0.6)
        ax[i].axhline(0, color="#ddd", lw=0.8)
        ax[i].set_ylabel(f"{name} PID")
        ax[i].legend(loc="upper right", ncol=3)

    for k, n in zip(MOTORS, "ABCD"):
        ax[5].plot(t, d[k], label=n)
    ax[5].set_ylabel("모터")
    ax[5].set_xlabel("시간 (초)")
    ax[5].legend(loc="upper right", ncol=4)

    if has_alt:
        tgt = np.where(d["alt_target"] > -50, d["alt_target"], np.nan)
        ax[6].plot(t, d["alt"], label="높이")
        ax[6].plot(t, tgt, "--", color="gray", label="목표 높이")
        ax[6].plot(t, d["vz"], alpha=0.5, label="위아래 속도 (m/s)")
        ax[6].set_ylabel("높이 (m)")
        ax[6].set_xlabel("시간 (초)")
        ax[6].legend(loc="upper right", ncol=3)

    for a in ax:
        a.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(png, dpi=100)
    print(f"\n그래프 저장: {png}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("--flight", type=int, help="그래프로 볼 비행 번호 (1부터, 기본: 마지막)")
    ap.add_argument("--no-show", action="store_true", help="창 띄우지 않기")
    args = ap.parse_args()

    d = load(args.csv)
    flights = split_flights(d)
    print(f"비행 {len(flights)}회")
    for n, (a, b) in enumerate(flights, 1):
        summary(part(d, a, b), f"비행 #{n}")

    n = args.flight or len(flights)
    if not 1 <= n <= len(flights):
        sys.exit(f"--flight 는 1 ~ {len(flights)}")
    a, b = flights[n - 1]
    png = f"{os.path.splitext(args.csv)[0]}_비행{n}.png"
    plot(part(d, a, b), f"비행 #{n}", png)
    if not args.no_show:
        plt.show()


if __name__ == "__main__":
    main()
