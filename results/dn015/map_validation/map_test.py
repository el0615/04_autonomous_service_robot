"""DN015 stationary Isaac Sim map A/B. Cancel all goals and teleop first.
check reads /map only. Use a map name to request a runtime map change.
Legacy version arguments are accepted. Switching to v4 requires its original files.
No motion commands, parameter changes or edits to launch files.
"""

import argparse, csv
import hashlib
from pathlib import Path
import math
import time
import yaml

MAPS = Path(__file__).resolve().parents[2] / "maps"
# Keep the experiment IDs in changes.csv and accept them in old commands.
MAP_NAMES = {"v3": "baseline", "v4": "v4", "v5": "filtered", "v6": "navigation"}
HASH = {
    "v6": "d4340b9316fc508fe70098b026816c0fea21d99646ebff1893aa50f85dcc0607",
    "v5": "20eb2e19af756d80a29efaf27b936fcbc6cfdcc210e87cddbbc4a5eb4b148e48",
    "v3": "686347570da2b65f00a2c645a1107458d8a7ec1da0e623d5de75d10d7d66dbc7",
    "v4": "5c210bcd4510d20827cf9bce6d39c0a5317f1cbe74593d72892aec7b1dff288c",
}
W, H = 663, 1100


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def location(ver):
    suffix = "no_step_v4" if ver == "v4" else MAP_NAMES[ver]
    return MAPS / f"full_warehouse_{suffix}.yaml"


def load(ver):
    name = location(ver)
    params = yaml.safe_load(name.read_text())
    require(
        params
        == dict(
            image=name.stem + ".pgm",
            mode="trinary",
            resolution=0.05,
            origin=[-6.357, -31.465, 0],
            negate=0,
            occupied_thresh=0.65,
            free_thresh=0.196,
        ),
        f"YAML 불일치 {name}",
    )
    raw = name.with_suffix(".pgm").read_bytes()
    require(hashlib.sha256(raw).hexdigest() == HASH[ver], f"PGM 원본 불일치 {name}")
    return name, grid_bytes(raw)


def grid_bytes(raw):
    pix = raw[16:]
    lut = bytes.maketrans(bytes([0, 205, 254]), bytes([100, 255, 0]))
    return b"".join(pix[i * W : (i + 1) * W] for i in reversed(range(H))).translate(lut)


def identify(msg, refs):
    info = msg.info
    p, q = info.origin.position, info.origin.orientation
    values = [info.resolution, p.x, p.y, p.z, q.x, q.y, q.z, abs(q.w)]
    if (
        (info.width, info.height) != (W, H)
        or msg.header.frame_id.strip("/") != "map"
        or not all(
            math.isclose(v, r, abs_tol=1e-5)
            for v, r in zip(values, [0.05, -6.357, -31.465, 0, 0, 0, 0, 1])
        )
    ):
        return "unknown"
    grid = memoryview(msg.data).tobytes()
    return next((v for v, (_, cells) in refs.items() if grid == cells), "unknown")


def references():
    # Reconstruct reference grids only in memory. Older map files are optional.
    name, data = load("v6")
    refs = {"v6": (name, data)}
    raw = bytearray(name.with_suffix(".pgm").read_bytes())
    with Path(__file__).with_name("changes.csv").open(newline="") as fp:
        rows = list(csv.DictReader(fp))
    for new, old, count in [("v6", "v5", 25), ("v5", "v4", 74), ("v4", "v3", 12)]:
        changes = [r for r in rows if r["version"] == new]
        require(len(changes) == count, "변경 목록 불일치")
        for r in changes:
            x, y = int(r["pgm_col"]), int(r["pgm_row"])
            i = 16 + y * W + x
            require(
                0 <= x < W and 0 <= y < H and raw[i] == 254, "좌표 또는 자유 셀 불일치"
            )
            old_pixel = int(r["from_pgm"])
            require(
                old_pixel in (0, 205) and int(r["to_pgm"]) == 254, "invalid cell change"
            )
            raw[i] = old_pixel
        require(hashlib.sha256(raw).hexdigest() == HASH[old], old + " 변경 이력 불일치")
        refs[old] = (location(old), grid_bytes(bytes(raw)))
    return refs


def run(action):
    refs = references()
    if action == "offline":
        print("[OK] Navigation PGM/YAML and all reference grids verified")
        return
    import rclpy
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from nav_msgs.msg import OccupancyGrid
    from nav2_msgs.srv import LoadMap

    rclpy.init(args=[])
    node = rclpy.create_node("dn015_map_validation")
    try:
        received = []
        node.create_subscription(
            OccupancyGrid,
            "/map",
            lambda m: received.append(identify(m, refs)),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )

        def wait_for_map(target=None):
            end = time.monotonic() + 8
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.2)
                if received and (target is None or received[-1] == target):
                    require(
                        node.count_publishers("/map") == 1, "/map 단일 발행자 확인 실패"
                    )
                    return received[-1]
            raise RuntimeError("/map 수신 또는 전환 확인 실패. check로 다시 조회해 줘.")

        current = wait_for_map()
        print("[MAP]", MAP_NAMES.get(current, current))
        require(
            current in refs,
            "현재 /map이 등록된 지도와 일치하지 않아. 전환 취소.",
        )
        if action in ("check", current):
            return
        # Verify both the destination and the rollback copy before a live switch.
        load(current)
        load(action)
        require(node.count_publishers("/map") == 1, "지도 중복 발행 확인 필요")
        client = node.create_client(LoadMap, "/map_server/load_map")
        require(client.wait_for_service(timeout_sec=4), "지도 전환 서비스 없음")
        received.clear()
        req = LoadMap.Request()
        req.map_url = str(refs[action][0])
        future = client.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=15)
        require(future.done(), "응답 시간 초과. 주행 전 check로 현재 지도 확인 필요")
        res = future.result()
        require(res.result == 0, f"LoadMap result={res.result}")
        require(identify(res.map, refs) == action, "서비스 결과 불일치. check 필요")
        wait_for_map(action)
        print(
            "[VERIFIED] /map",
            MAP_NAMES[action],
            "| 모든 셀 일치. RViz에서 위치와 Global Costmap을 확인해 줘.",
        )
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    versions = {name: ver for ver, name in MAP_NAMES.items()}
    ap.add_argument(
        "action",
        nargs="?",
        default="check",
        choices=["offline", "check", *MAP_NAMES],
        type=lambda arg: versions.get(arg, arg),
        metavar="{offline,check,baseline,filtered,navigation,v4}",
    )
    try:
        run(ap.parse_args().action)
    except Exception as err:
        raise SystemExit("[CHECK] " + str(err))
