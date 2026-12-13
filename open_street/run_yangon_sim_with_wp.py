import math
import time
import mujoco
import mujoco.viewer

# Square အလယ်ဗဟို (South Oakkalapa <-> ShweDagon) = MuJoCo (0, 0)
# ORIGIN_LAT = 16.835360134668186
# ORIGIN_LON = 96.16593157524399

# New MuJoCo Center (0, 0), ROM DYNAMICS OFFICE
ORIGIN_LAT = 16.852642
ORIGIN_LON = 96.183950

XML_PATH = "open_street/yangon_drone_sim.xml"


# WGS84 ellipsoid constants
WGS84_A = 6378137.0
WGS84_F = 1.0 / 298.257223563
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)

# စမ်းသပ်ပျံသန်းမည့် Waypoints: (lat, lon, altitude_meters)
# ၁။ ShweDagon Pagoda -> ၂။ Center -> ၃။ South Oakkalapa Pagoda
WAYPOINTS_LLA = [
    (16.807570902636108, 96.14577769879806, 140.0),
    (16.835360134668186, 96.16593157524399, 160.0),
    (16.863149366700263, 96.18608545168992, 150.0),
]

CRUISE_SPEED_MPS = 35.0  # Simulation test speed (m/s)


def meters_per_degree_wgs84(lat_deg: float) -> tuple[float, float]:
    """ပေးထားသော latitude တွင် 1 degree lat/lon ၏ meter အကွာအဝေးကို တွက်ချက်ခြင်း"""
    lat_rad = math.radians(lat_deg)
    sin_lat = math.sin(lat_rad)
    cos_lat = math.cos(lat_rad)
    w = math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    m_lat = (WGS84_A * (1.0 - WGS84_E2)) / (w ** 3) * (math.pi / 180.0)
    m_lon = (WGS84_A / w) * cos_lat * (math.pi / 180.0)
    return m_lat, m_lon


def latlon_to_mujoco_xy(
    lat: float,
    lon: float,
    origin_lat: float = ORIGIN_LAT,
    origin_lon: float = ORIGIN_LON,
) -> tuple[float, float]:
    """(lat, lon) degrees ကို MuJoCo local (x_east, y_north) meters အဖြစ် ပြောင်းလဲခြင်း"""
    mid_lat = 0.5 * (lat + origin_lat)
    m_per_deg_lat, m_per_deg_lon = meters_per_degree_wgs84(mid_lat)
    x_east = (lon - origin_lon) * m_per_deg_lon
    y_north = (lat - origin_lat) * m_per_deg_lat
    return x_east, y_north


def build_xyz_waypoints(waypoints_lla: list[tuple[float, float, float]]) -> list[tuple[float, float, float]]:
    """(lat, lon, alt) list ကို MuJoCo (x, y, z) meters list အဖြစ် ပြောင်းခြင်း"""
    xyz_list = []
    for lat, lon, alt in waypoints_lla:
        x, y = latlon_to_mujoco_xy(lat, lon)
        xyz_list.append((x, y, alt))
    return xyz_list


def yaw_to_quat_wxyz(yaw_rad: float) -> list[float]:
    """Z-axis yaw angle (radians) ကို MuJoCo quaternion [w, x, y, z] အဖြစ် ပြောင်းခြင်း"""
    half = 0.5 * yaw_rad
    return [math.cos(half), 0.0, 0.0, math.sin(half)]


def run_sim():
    if len(WAYPOINTS_LLA) < 2:
        raise ValueError("WAYPOINTS_LLA ထဲတွင် အနည်းဆုံး waypoint ၂ ခု ထည့်သွင်းရန် လိုအပ်ပါသည်။")

    waypoints_xyz = build_xyz_waypoints(WAYPOINTS_LLA)
    for idx, (lla, xyz) in enumerate(zip(WAYPOINTS_LLA, waypoints_xyz)):
        print(
            f"WP {idx + 1}: Lat/Lon=({lla[0]:.6f}, {lla[1]:.6f}), Alt={lla[2]:.1f}m "
            f"-> MuJoCo XYZ=({xyz[0]:+.2f}, {xyz[1]:+.2f}, {xyz[2]:.2f})m"
        )

    model = mujoco.MjModel.from_xml_path(XML_PATH)
    data = mujoco.MjData(model)

    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "test_drone")
    qpos_adr = model.jnt_qposadr[model.body_jntadr[body_id]]

    seg_idx = 0
    seg_start_time = time.perf_counter()

    with mujoco.viewer.launch_passive(model, data) as viewer:
        viewer.cam.lookat[:] = [0.0, 0.0, 0.0]
        viewer.cam.distance = 6500.0
        viewer.cam.elevation = -75.0
        viewer.cam.azimuth = 0.0

        while viewer.is_running():
            p0 = waypoints_xyz[seg_idx]
            p1 = waypoints_xyz[seg_idx + 1]

            dx = p1[0] - p0[0]
            dy = p1[1] - p0[1]
            dz = p1[2] - p0[2]
            seg_dist = math.sqrt(dx * dx + dy * dy + dz * dz)
            seg_duration = max(seg_dist / max(CRUISE_SPEED_MPS, 1e-3), 1e-3)

            heading_yaw = math.atan2(dy, dx)
            quat = yaw_to_quat_wxyz(heading_yaw)

            elapsed = time.perf_counter() - seg_start_time
            alpha = min(elapsed / seg_duration, 1.0)

            px = p0[0] + alpha * dx
            py = p0[1] + alpha * dy
            pz = p0[2] + alpha * dz

            data.qpos[qpos_adr : qpos_adr + 3] = [px, py, pz]
            data.qpos[qpos_adr + 3 : qpos_adr + 7] = quat
            data.qvel[:] = 0.0

            mujoco.mj_step(model, data)
            viewer.sync()

            if alpha >= 1.0:
                seg_idx = (seg_idx + 1) % (len(waypoints_xyz) - 1)
                seg_start_time = time.perf_counter()


if __name__ == "__main__":
    run_sim()