# Load-cell test fixture

**Read HANDOFF.md first**, then cad/README.md.

- Source of truth for the current design (v2) is cad/build_fixture.py (CadQuery 2.8). Edit parameters there and regenerate with `python cad/build_fixture.py ref/gripper_base.stp`; do not hand-edit the STEP files in cad/out/.
- Units mm, Y up, gripper approaches from +Z, fingers close along X.
- After any geometry change: interference check, re-render previews, report exact screw/nut BOM.

## 舊版概念示意頁 index.html（v1，已過時，只在要改這個頁面時才看）

- 單一檔案 index.html，three.js r128 + OrbitControls（CDN 載入），不要改成 ES module 或其他框架
- 單位 mm，座標：Y 向上，夾爪從 +Z 方向接近
- 幾何用 B(w,h,d,x,y,z,color) / Cyl(r,len,x,y,z,color,axis) / Sph(r,x,y,z,color) 建立
- common 群組 = 三個版本共用的零件；groups[0..2] = 底盤滑動 / 方案A頂部滑軌 / 方案B撓性片
- 顏色一律用 :root 的 CSS 變數（--steel, --stand 等），要支援深色模式
- 標籤在 commonLabels / verLabels，改零件位置時要一起更新標籤座標
- 修改後用 python3 -m http.server 8000 開 http://localhost:8000 確認