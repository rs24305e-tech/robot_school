# my_package_interfaces/msg/DetectedObject.msg

# --- Identity / Semantic ---

# ロボット内部で使う安定ID（WorldModel側が管理。未設定なら空文字 ""）
string  object_id

# YOLOなどが出すクラス名
string  class_name       # "can", "bottle", "cup" など

# --- Geometry (robot coordinate frame) ---

# 物体の位置（ロボット座標系）
float32 x                 # [m] または [cm]（どちらかに統一）
float32 y
float32 z

# おおまかなサイズ情報
float32 radius            # 円筒近似の半径
float32 width             # 幅
float32 height            # 高さ
float32 depth             # 奥行き

# --- Recognition quality ---

# 認識の確からしさ
float32 confidence        # YOLOの確信度 [0,1]

# トラッキング用ID（DeepSORT/ByteTrackなどを入れる場合）
int32   tracking_id       # 未使用なら -1 などを入れてもよい

# --- Stack / Occlusion / Grasp (planning helper fields) ---

# スタック情報（積み重なり）
int32   stack_level        # 0 = テーブル直置き, 1 = その上, 2 = さらに上…
string  support_object_id  # 自分が乗っている「下の物体」の ID（なければ ""）

# 遮蔽・把持に関する評価（未使用なら 0.0）
float32 occlusion_prob     # 遮蔽されている確率（0.0〜1.0）
float32 grasp_score        # 把持しやすさスコア（0.0〜1.0）

# --- Task-level hint (optional) ---

# ターゲット候補かどうか（WorldModel/Plannerが設定する想定）
bool    is_target          # 初期は false でOK
