# lidar_slam 宣伝ポスト案（LiDAR SLAM を知らない人向け）

運用：本ポストはリンクなし＋GIF。リンクは自分のリプに張る。

添付 GIF: `promo_stairs_ja.gif`（日本語）/ `promo_stairs_en.gif`（英語）

---

## 日本語

### 案A：体験フック（メイン推奨）
**本ポスト**
センサーを持って建物を歩くだけで、3Dの地図ができていく。

自動運転やロボットが「自分がどこにいるか」を知るための技術（LiDAR SLAM）を、オープンソースで作っています。
インストール不要で、ブラウザでも試せます👇（リンクはリプに）

**リプ**
ブラウザで試す（データはアップロードされません）
https://rsasaki0109.github.io/lidar_slam/

コードはこちら。⭐もらえると励みになります
https://github.com/rsasaki0109/lidar_slam

（データ：GEODE dataset）

### 案B：「知らない人」向けの説明
**本ポスト**
「SLAM（スラム）」って知ってますか？
ロボット掃除機や自動運転車が、走りながら周りの地図を作り、同時に自分の位置を把握する技術です。

レーザーで周囲を測るセンサー（LiDAR）を持って階段を下りて上っただけで、この3D地図ができます。
誰でも使えるように、オープンソースで公開しています。

**リプ**
GitHub（⭐歓迎です）
https://github.com/rsasaki0109/lidar_slam
インストールなしでブラウザでも試せます
https://rsasaki0109.github.io/lidar_slam/

### 案C：ブラウザ体験訴求
**本ポスト**
ロボット用の3D地図作り、ブラウザだけでできます。
データはどこにもアップロードされず、手元のPCで計算されます。
・デモデータでワンクリック
・できた地図はダウンロード可能

**リプ**
ここから試せます
https://rsasaki0109.github.io/lidar_slam/
コード（⭐歓迎）
https://github.com/rsasaki0109/lidar_slam

---

## English

### Draft A: hook (main)
**Post**
Walk through a building holding a 3D laser sensor, and a 3D map builds itself.

This is LiDAR SLAM: how robots and self-driving cars map the world and work out where they are in it.
Open source, and you can try it in your browser with nothing to install. Links below 👇

**Reply**
Try it in your browser (nothing is uploaded):
https://rsasaki0109.github.io/lidar_slam/
Code, ⭐ if you like it:
https://github.com/rsasaki0109/lidar_slam
(Data: GEODE dataset)

### Draft B: explainer
**Post**
Ever wondered how a robot knows where it is?
It builds a map while it moves and locates itself in that same map. That's SLAM.

Here someone carries a LiDAR down a stairwell and back up, and the building appears in 3D.
Open source (BSD-2), and it runs in your browser too.

**Reply**
GitHub: https://github.com/rsasaki0109/lidar_slam
Browser demo: https://rsasaki0109.github.io/lidar_slam/

---

## 投稿のコツ
- 本ポストの末尾で「リンクはリプに👇」と一言誘導すると、リプまで見てもらいやすい。
- 専門用語は本ポストに出さない。技術的な詳細はリプのスレッドに続ける。
- スレッドの続き候補：Oxford の3回の散歩が1枚の地図に繋がる GIF、3DGS ドライブシミュレータ GIF。

---

## FPV 版 GIF（`promo_fpv_ja.gif` / `promo_fpv_en.gif`）

地図ができていく上空視点（約11秒）→ できた地図の中を一人称で歩く視点（約9秒）。約21秒、約11MB。
データ: Koide et al. Hard Point Cloud Localization Dataset `outdoor_hard_02a`（CC BY 4.0、Livox MID-360 手持ち）。
CC BY のためクレジットを GIF 下部に記載済み。

再現:
```bash
python3 tools/readme_media/scale_imu_bag.py outdoor_hard_02a scaled
# rko_lio_mid360_handheld_outdoor.yaml に base_frame: livox_frame / imu_topic: /livox/imu / lidar_topic: /livox/points を追記して rko.yaml
python -m lidarslam map scaled --odometry-params rko.yaml --backend-params lidarslam/param/lidarslam.yaml --out run
python3 tools/readme_media/render_lidar_demo.py --mode slam --overview --bag scaled \
  --estimate run/odometry_tum.txt --out build/x.gif --frames 150 --width 640 --height 360 --zcut 4.0
python3 tools/readme_media/render_fpv_flythrough.py --bag scaled --estimate run/odometry_tum.txt \
  --out-dir fpv --start 180 --end 245 --frames 120 --eye-up 0.5
python3 docs/outreach/intro-2026-12/make_promo_fpv_gif.py build fpv promo_fpv_ja.gif ja
```
SLAM 実行は pip wheel（lidarslam 0.13.0）で 48 秒、ループクロージャ 0 件のため dense な `odometry_tum.txt` を使用。

---

## ブラウザ版 GIF（`promo_browser_ja.gif` / `promo_browser_en.gif`）— WebAssembly 訴求

公開サイトのブラウザアプリ（https://rsasaki0109.github.io/lidar_slam/）を Playwright（ヘッドレス Chromium）で録画。
トップ画面 →「デモで試す」→「一周して戻る 4 分の走行」を 4 倍速で開始 → 地図が育つ → ループ閉じ込み → 保存パネル → 地図を回転。
約21秒、約12〜13MB。データ：Livox MID-360 公開走行データ（Zenodo 14841855、CC BY 4.0）、GIF 下部に記載。

### 本ポスト
LiDAR SLAM、ブラウザだけで動きます。

歩きながら撮ったセンサーデータを放り込むと、3Dの地図ができあがる。インストールは不要で、データもどこにもアップロードされず、全部あなたのPCの中で計算されます。

センサーがなくても、サンプルデータでワンクリックで試せます👇（リンクはリプに）

### リプ
ブラウザで試す
https://rsasaki0109.github.io/lidar_slam/

仕組み：ロボット用の地図作りの処理を丸ごとWebAssemblyにして、ブラウザの中で動かしています。できた地図はPCD / PLY / LASで保存できます。

コード（⭐もらえると励みになります）
https://github.com/rsasaki0109/lidar_slam

（GIFのデータ：Livox MID-360 公開走行データ, Zenodo 14841855, CC BY 4.0）

### 再現
```bash
node docs/outreach/intro-2026-12/record_browser_demo.js OUTDIR ja   # MARK 行の start/framed/done/orbit を控える
python3 docs/outreach/intro-2026-12/make_browser_demo_gif.py OUTDIR/page@*.webm promo_browser_ja.gif ja WORK START,FRAMED,DONE,ORBIT
```

---

## LinkedIn（添付：`promo_browser_en.mp4` / `promo_browser_ja.mp4`、リンクは最初のコメントに）

### English
I made LiDAR SLAM run entirely in a web browser.

LiDAR SLAM is how robots and self-driving cars build a 3D map while working out where they are in it. It usually means installing ROS, building C++ code and tuning parameters before you see a single map.

With lidar_slam, you open a web page instead:
• Drop in a ROS 2 / ROS 1 bag, or try the built-in demo drive
• Odometry, loop closure and pose-graph optimization run on your own machine as WebAssembly
• Nothing is uploaded, which matters when the data belongs to a client or a site
• Save the map as PCD, PLY, LAS or an Autoware point cloud map

The same pipeline also runs as ROS 2 packages (Humble, Jazzy) or from pip without ROS 2. It is open source under BSD-2.

It's for anyone who works with 3D scans: surveying, construction, digital twins, robotics, or students who want to see how SLAM works without a day of setup.

Try it and tell me what breaks. Links in the first comment.

#LiDAR #SLAM #WebAssembly #Robotics #PointCloud #DigitalTwin #OpenSource

**First comment**
Try it in your browser: https://rsasaki0109.github.io/lidar_slam/
Code (a ⭐ helps): https://github.com/rsasaki0109/lidar_slam
Video data: Livox MID-360 public drive, Zenodo 14841855 (CC BY 4.0). The mapping part of the video is sped up.

### 日本語
LiDAR SLAM を、Webブラウザだけで動くようにしました。

LiDAR SLAM は、ロボットや自動運転車が「周りの3D地図を作りながら、自分の位置を求める」技術です。普通は ROS のインストール、C++ のビルド、パラメータ調整を済ませて、ようやく最初の地図が見られます。

lidar_slam なら、Webページを開くだけです。
• ROS 2 / ROS 1 の bag を置くか、内蔵のデモデータで試せる
• オドメトリ、ループ閉じ込み、ポーズグラフ最適化まで WebAssembly で手元のPCの中で実行
• データはどこにもアップロードされないので、お客様や現場のデータでも安心
• 地図は PCD / PLY / LAS / Autoware 用点群地図で保存

同じ処理は ROS 2 パッケージ（Humble / Jazzy）や、ROS 2 なしの pip でも動きます。BSD-2 のオープンソースです。

測量、建設、デジタルツイン、ロボット開発の方、SLAM を手軽に触ってみたい学生の方にも使ってほしいです。動かなかった点などのフィードバック大歓迎です。リンクは最初のコメントに。

#LiDAR #SLAM #WebAssembly #ロボティクス #点群 #デジタルツイン #オープンソース

**最初のコメント**
ブラウザで試す：https://rsasaki0109.github.io/lidar_slam/
コード（⭐いただけると励みになります）：https://github.com/rsasaki0109/lidar_slam
動画のデータ：Livox MID-360 公開走行データ（Zenodo 14841855、CC BY 4.0）。地図ができる部分は早送りです。
