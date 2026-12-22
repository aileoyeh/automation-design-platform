# 首頁原始檔

- `scene.py`：設備立體圖的模型與打光（Python 3.13，`pip install bpy pillow`）。`python scene.py out 2400 150` 約 9 分鐘。
- `pack.py`：`python pack.py out tools-src/home`，轉成網頁用的 `machine.webp` 與 `id.png`（每個零件一個灰階值，用來判斷點到哪個零件）。
- `home.css`、`home.js`：首頁樣式與互動；編號位置在 `home.js` 的 `MARK`。
- `build.py`：把以上內容寫進 `index.html`。只改樣式或文字時跑這一步即可。
