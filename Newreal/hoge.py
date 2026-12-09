import os
import cv2
import numpy as np

# 赤色は２つの領域にまたがります！！
# np.array([色相(H:0-180), 彩度(S:0-255), 明度(V:0-255)])
# 各値は撮影環境に合わせて適宜調整する！！
LOW_COLOR1 = np.array([0, 120, 80])
HIGH_COLOR1 = np.array([10, 255, 255])
LOW_COLOR2 = np.array([168, 120, 80])
HIGH_COLOR2 = np.array([180, 255, 255])

MIN_AREA = 50 # ノイズ除外用の最小面積（小さい赤も検出したい場合は小さくする）

def labelingAll(img_input, save_img=True, verbose=True, out_path="out_img.jpg"):
    if isinstance(img_input, np.ndarray):
        if img_input.ndim != 3 or img_input.shape[2] != 3 or img_input.size == 0:
            raise ValueError("HSV画像は高さ×幅×3チャンネルのNumPy配列である必要があります。")
        hsv = img_input
        # 保存用にBGR画像へ戻す（save_img=False なら変換をスキップ）
        img = cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR) if save_img else None
    elif isinstance(img_input, (str, os.PathLike)):
        img = cv2.imread(os.fspath(img_input)) # 画像を読み込む
        if img is None:
            raise FileNotFoundError(f"画像を読み込めませんでした: {img_input}")
        # 平滑化してノイズやJPEG圧縮のムラを抑えてからHSVに変換する
        blurred = cv2.GaussianBlur(img, (5, 5), 0)
        hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV) # BGRからHSVに変換
    else:
        raise TypeError("引数には画像ファイルパスまたはHSV画像(numpy.ndarray)を指定してください。")

    # 画像全体のサイズ（左上を(0, 0)としたときの座標範囲）
    img_h, img_w = hsv.shape[:2]
    image_max_coord = (img_w - 1, img_h - 1)

    bin_img1 = cv2.inRange(hsv, LOW_COLOR1, HIGH_COLOR1) # マスクを作成
    bin_img2 = cv2.inRange(hsv, LOW_COLOR2, HIGH_COLOR2)
    mask = cv2.bitwise_or(bin_img1, bin_img2) # マスクを合成（加算によるオーバーフロー防止）

    # モルフォロジー変換で領域内の穴埋め・結合と微小なノイズ除去を行う
    close_kernel = np.ones((5, 5), np.uint8)
    open_kernel = np.ones((3, 3), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, close_kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, open_kernel)

    num_labels, label_img, stats, centroids = cv2.connectedComponentsWithStats(mask) # 連結成分でラベリングする

    # 一番大きい枠（w * h が最大）を探す（インデックス0は背景なので1から開始）
    max_box = None
    max_box_area = 0
    for index in range(1, num_labels):
        x, y, w, h, s = map(int, stats[index])
        if s < MIN_AREA:
            continue
        box_area = w * h
        if box_area > max_box_area:
            max_box_area = box_area
            max_box = (x, y, w, h, s)

    if max_box is None:
        if verbose:
            print("赤色の領域が検出されませんでした。")
            print(f"カメラ画像全体の座標: 左上 (0, 0) 〜 右下 {image_max_coord}（幅x高さ: {img_w}x{img_h}）")
        if save_img:
            out_img = cv2.bitwise_and(img, img, mask=mask)
            cv2.imwrite(out_path, out_img)
        return None, img_w / 20

    x, y, w, h, s = max_box
    center_x = x + w // 2 # 一番大きい枠の中心X座標（左上基準）
    center_y = y + h // 2 # 一番大きい枠の中心Y座標（左上基準）

    if save_img:
        out_img = cv2.bitwise_and(img, img, mask=mask) # 元画像から特定の色を抽出
        # 一番大きい枠と中心点を描画
        cv2.rectangle(out_img, (x, y), (x + w, y + h), (255, 0, 255), 2)
        cv2.circle(out_img, (center_x, center_y), 5, (0, 255, 0), -1)
        cv2.putText(out_img, f"({center_x}, {center_y})", (max(0, center_x - 30), max(15, center_y - 10)),
                    cv2.FONT_HERSHEY_PLAIN, 1.2, (255, 255, 0), 1)
        cv2.imwrite(out_path, out_img) # 書き出す

    if verbose:
        print(f"一番大きい枠の中心座標: ({center_x}, {center_y})")
        print(f"カメラ画像全体の座標: 左上 (0, 0) 〜 右下 {image_max_coord}（幅x高さ: {img_w}x{img_h}）")

    return (img_w / 2 - center_x, img_w / 20)

# labelling(...) でも呼び出せるようにする
labelling = labelingAll


if __name__ == '__main__':
    position, center_range = labelling("WIN_20261208_17_12_34_Pro.jpg") # ファイル名を入力
    print(f"{position}::::{center_range}")

    # HSV画像を渡して呼び出す例
    # bgr = cv2.imread("WIN_20261208_17_12_34_Pro.jpg")
    # hsv = cv2.cvtColor(cv2.GaussianBlur(bgr, (5, 5), 0), cv2.COLOR_BGR2HSV)
    # position, center_range = labelingAll(hsv)
    # print(f"{position}::::{center_range}")