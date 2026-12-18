"""Build a .pcd map from /cloud_registered in a bag (already in the LIO map frame), plus a top/side PNG.
Usage: build_map_from_bag.py BAG_DIR OUT.pcd [voxel_m=0.05]   (run with PYTHONNOUSERSITE=1 for matplotlib)
FAST-LIO's own pcd_save is commented out in this build; recording /cloud_registered is the way to get a map."""
import sys, numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry
from sensor_msgs_py import point_cloud2

bag, out, voxel = sys.argv[1], sys.argv[2], float(sys.argv[3]) if len(sys.argv) > 3 else 0.05
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
r.set_filter(rosbag2_py.StorageFilter(topics=['/cloud_registered', '/Odometry']))
keys = None; chunks = []; traj = []; n_scans = 0
while r.has_next():
    topic, data, t = r.read_next()
    if topic == '/Odometry':
        p = deserialize_message(data, Odometry).pose.pose.position; traj.append((p.x, p.y, p.z)); continue
    m = deserialize_message(data, PointCloud2)
    a = point_cloud2.read_points_numpy(m, field_names=('x', 'y', 'z'), skip_nans=True).astype(np.float32)
    if len(a):
        k = np.floor(a / voxel).astype(np.int32)
        chunks.append(np.unique(k, axis=0))
    n_scans += 1
    if len(chunks) > 200:  # merge periodically to bound memory
        chunks = [np.unique(np.vstack(chunks), axis=0)]
vox = np.unique(np.vstack(chunks), axis=0)
pts = ((vox + 0.5) * voxel).astype(np.float32)
traj = np.array(traj)
# drop isolated outliers far beyond the flown area (keep everything within 40 m det_range)
print("scans %d -> %d points at %.0f cm voxels" % (n_scans, len(pts), voxel * 100))
lo, hi = np.percentile(pts, 1, axis=0), np.percentile(pts, 99, axis=0)
print("map extent (1-99 pct): x %.1f..%.1f  y %.1f..%.1f  z %.1f..%.1f m  (%.1f x %.1f x %.1f m)" % (lo[0], hi[0], lo[1], hi[1], lo[2], hi[2], *(hi - lo)))
print("trajectory: %d poses, path length %.1f m, start->end %.2f m" % (len(traj), np.sum(np.linalg.norm(np.diff(traj, axis=0), axis=1)), np.linalg.norm(traj[-1] - traj[0])))
with open(out, 'wb') as f:
    f.write(("# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
             "WIDTH %d\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS %d\nDATA binary\n" % (len(pts), len(pts))).encode())
    f.write(pts.tobytes())
print("wrote", out)
try:
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(16, 7))
    zlo = lo[2]
    band = pts[(pts[:, 2] > zlo + 0.3) & (pts[:, 2] < hi[2] - 0.3)]  # walls and objects, without floor and ceiling
    ax[0].scatter(band[:, 0], band[:, 1], s=0.2, c=band[:, 2], cmap='viridis')
    ax[0].plot(traj[:, 0], traj[:, 1], 'r-', lw=1, label='flight path'); ax[0].plot(traj[0, 0], traj[0, 1], 'go', label='start')
    ax[0].set_aspect('equal'); ax[0].set_title('Top view (floor and ceiling removed)'); ax[0].set_xlabel('x [m]'); ax[0].set_ylabel('y [m]'); ax[0].legend()
    ax[1].scatter(pts[:, 0], pts[:, 2], s=0.2, c='k'); ax[1].plot(traj[:, 0], traj[:, 2], 'r-', lw=1)
    ax[1].set_aspect('equal'); ax[1].set_title('Side view (x-z)'); ax[1].set_xlabel('x [m]'); ax[1].set_ylabel('z [m]')
    fig.tight_layout(); png = out.rsplit('.', 1)[0] + '.png'; fig.savefig(png, dpi=110); print("wrote", png)
except Exception as e:
    print("no image:", e)
