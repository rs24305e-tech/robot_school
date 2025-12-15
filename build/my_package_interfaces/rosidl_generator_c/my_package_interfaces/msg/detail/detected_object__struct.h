// NOLINT: This file starts with a BOM since it contain non-ASCII characters
// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from my_package_interfaces:msg/DetectedObject.idl
// generated code does not contain a copyright notice

#ifndef MY_PACKAGE_INTERFACES__MSG__DETAIL__DETECTED_OBJECT__STRUCT_H_
#define MY_PACKAGE_INTERFACES__MSG__DETAIL__DETECTED_OBJECT__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'object_id'
// Member 'class_name'
// Member 'support_object_id'
#include "rosidl_runtime_c/string.h"

/// Struct defined in msg/DetectedObject in the package my_package_interfaces.
/**
  * my_package_interfaces/msg/DetectedObject.msg
 */
typedef struct my_package_interfaces__msg__DetectedObject
{
  /// --- Identity / Semantic ---
  /// ロボット内部で使う安定ID（WorldModel側が管理。未設定なら空文字 ""）
  rosidl_runtime_c__String object_id;
  /// YOLOなどが出すクラス名
  /// "can", "bottle", "cup" など
  rosidl_runtime_c__String class_name;
  /// --- Geometry (robot coordinate frame) ---
  /// 物体の位置（ロボット座標系）
  /// [m] または [cm]（どちらかに統一）
  float x;
  float y;
  float z;
  /// おおまかなサイズ情報
  /// 円筒近似の半径
  float radius;
  /// 幅
  float width;
  /// 高さ
  float height;
  /// 奥行き
  float depth;
  /// --- Recognition quality ---
  /// 認識の確からしさ
  /// YOLOの確信度 [0,1]
  float confidence;
  /// トラッキング用ID（DeepSORT/ByteTrackなどを入れる場合）
  /// 未使用なら -1 などを入れてもよい
  int32_t tracking_id;
  /// --- Stack / Occlusion / Grasp (planning helper fields) ---
  /// スタック情報（積み重なり）
  /// 0 = テーブル直置き, 1 = その上, 2 = さらに上…
  int32_t stack_level;
  /// 自分が乗っている「下の物体」の ID（なければ ""）
  rosidl_runtime_c__String support_object_id;
  /// 遮蔽・把持に関する評価（未使用なら 0.0）
  /// 遮蔽されている確率（0.0〜1.0）
  float occlusion_prob;
  /// 把持しやすさスコア（0.0〜1.0）
  float grasp_score;
  /// --- Task-level hint (optional) ---
  /// ターゲット候補かどうか（WorldModel/Plannerが設定する想定）
  /// 初期は false でOK
  bool is_target;
} my_package_interfaces__msg__DetectedObject;

// Struct for a sequence of my_package_interfaces__msg__DetectedObject.
typedef struct my_package_interfaces__msg__DetectedObject__Sequence
{
  my_package_interfaces__msg__DetectedObject * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} my_package_interfaces__msg__DetectedObject__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // MY_PACKAGE_INTERFACES__MSG__DETAIL__DETECTED_OBJECT__STRUCT_H_
