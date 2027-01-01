"""Generate a 3D-printable mount for ESP32-S3-N16R8 CAM by modifying nicla-mount.stl.

Giu nguyen phan tay kep gong kinh goc cua nicla-mount.stl (lap khop 100% vao head-frame.stl),
thay khay Nicla 23x23 mm bang khay cho board ESP32-S3-WROOM-1 N16R8 CAM:
  - Giu dung tam ong kinh OV3660 va goc nguoc mat (+14.2 deg pitch, +10.9 deg yaw, ~5 cm truoc mat)
  - Cua so mat truoc rong 19x26.5 mm cho ong kinh OV3660 + cap FPC (khong bi che goc)
  - Cua so phu phia duoi de bam nut RST/BOOT khong can thao mach
  - Khe duoi day rong 24 mm cho ca 2 cong USB-C (UART + USB) va dau cam day day
  - Lung ho rong cho 2 hang chan header da han san + tan nhiet

Ban co the mo truc tiep file `esp32s3-mount.stl` trong Autodesk Fusion (Insert -> Insert Mesh)
hoac chinh thong so ben duoi roi chay lai script nay de xuat lai STL trong 1 giay.
"""

from pathlib import Path
import manifold3d
import numpy as np
import trimesh

# === THONG SO DO THUC TE BOARD ESP32-S3-N16R8 CAM (29 x 57 mm, USB-C cach mep phai 5 mm) ===
PCB_W = 29.6            # chieu ngang PCB (29.0 mm + 0.6 mm dung sai in 3D)
PCB_H = 57.6            # chieu dai PCB (57.0 mm + 0.6 mm dung sai in 3D)
CAM_FROM_TOP = 16.0     # tam ong kinh OV3660 cach mep tren ~16 mm
WALL = 2.6              # do day thanh khay (chac chan, chiu duoc day USB-C)
POCKET_DEPTH = 10.6     # du sau cho PCB 1.6mm + WROOM 3.2mm + module OV3660 ~5.5mm
FRONT_BEZEL = 2.4       # do day mat truoc giu board

CAM_WIN_W = 19.6        # cua so ong kinh OV3660 + cap FPC + socket trang giua mach
CAM_WIN_TOP = 10.0      # tinh tu tam ong kinh len tren (mm)
CAM_WIN_BOT = -18.5     # tinh tu tam ong kinh xuong duoi (mm)

# Cong USB-C cach mep phai 5.0 mm (u_right_pcb = +14.5 -> mep phai cong o +9.5 mm)
# Mo khe tu u = -10.5 den u = +12.5 (rong 23.0 mm): thua cho dau cam USB-C day khong bi can,
# van giu 2 go chan day (2.3 mm ben phai, 4.3 mm ben trai) de board ty chac khong tuot.
USBC_U_MIN = -10.5
USBC_U_MAX = 12.5
ARM_CUT_X = 141.5       # mat cat giu nguyen tay kep gong kinh goc

# Tam & huong ong kinh goc do tu nicla-mount.stl (~5 cm truoc mat, nguoc +14.2 deg, chech trong +10.9 deg)
CAM_CENTER = np.array([125.54, -46.77, -202.80], dtype=np.float64)
CAM_NORMAL = np.array([-0.1833, 0.2451, 0.9520], dtype=np.float64)
CAM_NORMAL /= np.linalg.norm(CAM_NORMAL)


def make_box(x0, x1, y0, y1, z0, z1) -> trimesh.Trimesh:
    extents = [x1 - x0, y1 - y0, z1 - z0]
    center = [(x0 + x1) * 0.5, (y0 + y1) * 0.5, (z0 + z1) * 0.5]
    return trimesh.creation.box(extents=extents, transform=trimesh.transformations.translation_matrix(center))


def build_frame_transform(origin: np.ndarray, normal: np.ndarray) -> np.ndarray:
    """He truc cuc bo cua khay:
      u (local X) = sang phai (huong ve phia tay kep +X)
      v (local Y) = huong len tren (+Y)
      n (local Z) = huong ve phia mat nguoi (+Z)
    """
    world_up = np.array([0.0, 1.0, 0.0])
    u = np.cross(world_up, normal)
    u /= np.linalg.norm(u)
    if u[0] < 0:
        u = -u
    v = np.cross(normal, u)
    v /= np.linalg.norm(v)
    if v[1] < 0:
        v = -v
    T = np.eye(4)
    T[:3, 0] = u
    T[:3, 1] = v
    T[:3, 2] = normal
    T[:3, 3] = origin
    return T


def keep_largest_component(mesh: trimesh.Trimesh) -> trimesh.Trimesh:
    m = manifold3d.Manifold(
        manifold3d.Mesh(
            vert_properties=np.asarray(mesh.vertices, dtype=np.float32),
            tri_verts=np.asarray(mesh.faces, dtype=np.uint32),
        )
    )
    comps = m.decompose()
    if len(comps) <= 1:
        return mesh
    biggest = max(comps, key=lambda c: c.volume())
    out = biggest.to_mesh()
    return trimesh.Trimesh(vertices=out.vert_properties[:, :3], faces=out.tri_verts, process=True)


def main():
    hw = Path(__file__).resolve().parent
    orig_path = hw / "nicla-mount.stl"
    out_path = hw / "esp32s3-mount.stl"

    orig = trimesh.load_mesh(orig_path)
    assert orig.is_watertight, "nicla-mount.stl phai la mesh kin!"

    # 1. Giu nguyen phan tay kep gong kinh goc (X >= ARM_CUT_X)
    keep_box = make_box(ARM_CUT_X, 200.0, -120.0, 30.0, -250.0, -50.0)
    arm = keep_largest_component(orig.intersection(keep_box, engine="manifold"))

    # 2. Tao khay ESP32-S3-N16R8 CAM trong he toa do cuc bo (tam ong kinh OV3660 = goc 0,0,0)
    hw_in = PCB_W * 0.5
    hw_out = hw_in + WALL
    v_top_in = CAM_FROM_TOP
    v_bot_in = CAM_FROM_TOP - PCB_H
    v_top_out = v_top_in + WALL
    v_bot_out = v_bot_in - WALL

    n_front_in = 1.8
    n_front_out = n_front_in + FRONT_BEZEL
    n_back_in = n_front_in - POCKET_DEPTH
    n_back_out = n_back_in - WALL

    # Khoi vo ngoai
    cradle = make_box(-hw_out, hw_out, v_bot_out, v_top_out, n_back_out, n_front_out)

    # Cac khoi khoet (cutouts)
    cutouts = [
        # Long giu board PCB (28.6 x 70.0 mm)
        make_box(-hw_in, hw_in, v_bot_in, v_top_in, n_back_in, n_front_in),
        # Khe truot tu phia TREN xuong (lap/thao board ESP32-S3 de dang ma khong can be nhua)
        make_box(-hw_in, hw_in, v_top_in - 1.0, v_top_out + 3.0, n_back_in, n_front_in),
        # Ho lung rong 27.6 mm (vuot qua 2 hang chan header 25.4 mm han san, truot xuong khong vuong)
        make_box(-hw_in + 1.0, hw_in - 1.0, v_bot_in + 2.0, v_top_out + 3.0, n_back_out - 3.0, n_back_in + 1.0),
        # Cua so ong kinh OV3660 + cap FPC (mat truoc huong vao mat, 19.6 x 28.5 mm)
        make_box(-CAM_WIN_W * 0.5, CAM_WIN_W * 0.5, CAM_WIN_BOT, CAM_WIN_TOP, n_front_in - 1.0, n_front_out + 3.0),
        # Cua so duoi mat truoc (bam nut RST/BOOT + xem LED + giam trong luong in)
        make_box(-9.5, 9.5, v_bot_in + 4.5, CAM_WIN_BOT - 3.5, n_front_in - 1.0, n_front_out + 3.0),
        # Khe cong USB-C duoi day (lech phai dung vi tri cach mep phai 5mm, rong 23mm cho dau cam day)
        make_box(USBC_U_MIN, USBC_U_MAX, v_bot_out - 3.0, v_bot_in + 1.5, n_back_out - 3.0, n_front_out + 3.0),
        # Ranh nhe ben hong trai de giam trong luong & de day board ra
        make_box(-hw_out - 2.0, -hw_in + 0.5, v_bot_in + 10.0, v_top_in - 24.0, n_back_in + 1.5, n_front_in - 0.5),
    ]

    # Dat khay vao dung vi tri va goc nguoc mat cua nicla-mount.stl
    T = build_frame_transform(CAM_CENTER, CAM_NORMAL)
    cradle.apply_transform(T)

    # 3. Cau noi gia cuong gon gang giua dau tay kep goc va thanh phai khay ESP32-S3
    gusset = make_box(hw_in + 0.2, hw_out + 3.2, -14.0, v_top_out - 3.0, n_back_out + 1.0, n_front_out - 0.8)
    gusset.apply_transform(T)

    # Gop tay kep + cau noi + vo khay, sau do khoet tat ca cac lo/khe
    solid = trimesh.boolean.union([arm, gusset, cradle], engine="manifold")
    cut_union = trimesh.boolean.union([c.copy().apply_transform(T) for c in cutouts], engine="manifold")
    final_mesh = solid.difference(cut_union, engine="manifold")

    # Dam bao 1 khoi kin duy nhat
    final_mesh = keep_largest_component(final_mesh)

    final_mesh.export(out_path)
    print(f"EXPORTED: {out_path}")
    print(f"  Watertight: {final_mesh.is_watertight} | Volume: {final_mesh.volume/1000:.2f} cm3 | Faces: {len(final_mesh.faces)}")
    print(f"  Bounds: {np.round(final_mesh.bounds, 2).tolist()}")


if __name__ == "__main__":
    main()
