import numpy as np
import matplotlib.pyplot as plt
import cv2

def get_projective_matrix(coordinate_array,standard_array,image_degree):

    projective_transformation_matrix = cv2.getPerspectiveTransform(coordinate_array, standard_array)
    np.set_printoptions(precision=5, suppress=True)
    print (f"projective transformation matrix of {image_degree}degree is \n{projective_transformation_matrix}")

    return projective_transformation_matrix

def projective_transformation(img_bgr,projective_transformation_matrix, standard_array):
    row_image_rgb = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2RGB)

    # 元画像を射影変換し鳥瞰画像へ
    w2, h2 = standard_array.max(axis=0).astype(int) + 50 # 鳥瞰画像サイズを拡張（見た目の調整）
    projective_transformed_image = cv2.warpPerspective(row_image_rgb, projective_transformation_matrix, (w2,h2) )

    return projective_transformed_image

def show_image(projective_transformed_image):

    # Matplotlib 風の xlim, ylim をクロップで再現
    # xlim=(0,80) → x=0～80 切り出し
    # ylim=(70,0) → y=0～70 切り出し（上原点なので順序はそのまま）
    x1, x2 = 0, 210
    y1, y2 = 0, 105
    img_cropped = projective_transformed_image[y1:y2, x1:x2]

    # 10倍（scale=10）の大きさにリサイズ
    scale=10
    height, width = img_cropped.shape[:2]
    new_size = (width * scale, height * scale)
    img_resized = cv2.resize(img_cropped, new_size, interpolation=cv2.INTER_NEAREST)

    # ウィンドウを作って表示
    cv2.namedWindow('Transformed', cv2.WINDOW_NORMAL)  # 自由リサイズ可
    cv2.imshow('Transformed', img_resized)
    cv2.waitKey(0)       # 任意のキー入力待ち
    cv2.destroyAllWindows()

def pixel_to_real_coordinate(pt,projective_transformation_matrix):
    '''座標ptを変換行列Mで変換'''
    if isinstance(pt, (list, tuple)):
        pt = np.array(pt, dtype=np.float32)
    assert pt.ndim == 1 and pt.shape[0] == 2 # 1次元のx,y2要素を前提
    pt = np.append(pt, 1.0)
    pt = np.dot(projective_transformation_matrix, pt) # 射影行列で座標変換
    pt = pt / pt[2] # 第3要素が１となるよう按分
    pt = pt[:2] # x,y要素
    return tuple(pt.astype(int).tolist()) # 後でdrawMarkerで使うのでtupleにしておく    

def main():
    print(cv2.__version__)

    # 基準とする写真上の座標（単位px）
    coordinate_array_45 = np.array([(119,92), (219,93), (227,148), (112,149)], dtype=np.float32)
    # 基準とする実際の座標（単位cm）
    standard_array_45 = np.array([(17,11), (47,11), (47,32), (17,32)], dtype=np.float32)
    offset = np.array([30, 45], dtype=np.float32) 
    standard_array_45 = standard_array_45 + offset
    degree_of_camera_45 = 45

    projective_transfomation_matrix_45 = get_projective_matrix(coordinate_array_45, standard_array_45, degree_of_camera_45)

    projective_transformed_image_45 = projective_transformation(projective_transfomation_matrix_45, standard_array_45)

    show_image(projective_transformed_image_45)

    # 元画像におけるペットボトル座標
    pb_pts = [(963, 623), (1235, 711),]

    # 鳥瞰画像におけるペットボトル座標に変換
    for src_pt in pb_pts:
        dst_pt = pixel_to_real_coordinate(src_pt, projective_transfomation_matrix_45)
        print(f'{src_pt} ===> {dst_pt}')

if __name__ == "__main__":
    main()


    