import math
import time
import mujoco
import mujoco.viewer

XML_PATH = "yangon_drone_sim.xml"

# ShweDagon -> South Oakkalapa (local x, y in meters from square center)
START_XY = (-2148.124, -3075.360)
GOAL_XY = (2147.811, 3075.368)
FLIGHT_ALT_Z = 150.0
CRUISE_SPEED_MPS = 25.0  # Simulation test speed (m/s)


def run_sim():
    model = mujoco.MjModel.from_xml_path(XML_PATH)
    data = mujoco.MjData(model)

    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "test_drone")
    qpos_adr = model.jnt_qposadr[model.body_jntadr[body_id]]

    dx = GOAL_XY[0] - START_XY[0]
    dy = GOAL_XY[1] - START_XY[1]
    total_dist = math.hypot(dx, dy)
    heading_yaw = math.atan2(dy, dx)

    # Quaternion for yaw around Z axis: [w, x, y, z]
    half_yaw = 0.5 * heading_yaw
    quat = [math.cos(half_yaw), 0.0, 0.0, math.sin(half_yaw)]

    t0 = time.perf_counter()
    with mujoco.viewer.launch_passive(model, data) as viewer:
        # Top-down / elevated view for checking map alignment
        viewer.cam.lookat[:] = [0.0, 0.0, 0.0]
        viewer.cam.distance = 6500.0
        viewer.cam.elevation = -75.0
        viewer.cam.azimuth = 0.0

        while viewer.is_running():
            elapsed = time.perf_counter() - t0
            progress = min((elapsed * CRUISE_SPEED_MPS) / max(total_dist, 1e-6), 1.0)

            px = START_XY[0] + progress * dx
            py = START_XY[1] + progress * dy
            pz = FLIGHT_ALT_Z

            # Kinematic setpoint test (gravity ကို hover/position hold လုပ်ထားသည့်သဘော)
            data.qpos[qpos_adr : qpos_adr + 3] = [px, py, pz]
            data.qpos[qpos_adr + 3 : qpos_adr + 7] = quat
            data.qvel[:] = 0.0

            mujoco.mj_step(model, data)
            viewer.sync()

            if progress >= 1.0:
                t0 = time.perf_counter()  # Loop waypoint test


if __name__ == "__main__":
    run_sim()