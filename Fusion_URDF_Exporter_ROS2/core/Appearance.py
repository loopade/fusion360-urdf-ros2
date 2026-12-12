# -*- coding: utf-8 -*-
"""从 Fusion 装配里解析每个 occurrence 的显示颜色，供 URDF 材质使用。

Fusion 的外观优先级是 occurrence > body > component > 设计默认，所以必须先看
``occurrence.appearance``；只有它为空时才回退到 body。

同一 occurrence 有多个 body 且颜色不同时（例如 MG90S 的黑塑料外壳加灰铝输出
轴、J3 臂的白 ABS 加强件加钢齿轮），按体积最大的 body 取色——URDF 的一个
visual 只能挂一个材质，而导出的是整个 occurrence 的合并 STL，取视觉占主导的
那一块最接近 Fusion 的观感。

材质名用颜色本身生成（``mat_f6f6f3``），这样取值是确定的、纯 ASCII 的、天然
去重的，且从名字就能看出它是什么颜色；Fusion 里的外观原名写进 XML 注释。
"""

import adsk
import adsk.core
import adsk.fusion
import re

from ..utils import utils


# 读不到颜色时的兜底色。旧版导出器把 21 个零件全写成这个灰，保留它作为兜底
# 行为，避免个别无外观的零件直接变黑。
DEFAULT_RGBA = (0.700, 0.700, 0.700, 1.000)


def sanitize_name(name):
    """与 Link/Joint 完全一致的清洗规则，保证 link 名和外观字典的键能对上。"""
    return re.sub('[ :()]', '_', name)


def color_of(appearance):
    """从一个 Appearance 里取主色，返回 0-1 浮点的 (r, g, b, a)。

    纹理或程序化外观没有 Color 属性，这种情况返回 None，由调用方回退。
    """
    if appearance is None:
        return None
    try:
        props = appearance.appearanceProperties
        count = props.count
    except Exception:
        return None
    for i in range(count):
        try:
            value = props.item(i).value
        except Exception:
            continue
        if isinstance(value, adsk.core.Color):
            return (value.red / 255.0,
                    value.green / 255.0,
                    value.blue / 255.0,
                    value.opacity / 255.0)
    return None


def resolve_color(occ):
    """返回 (rgba, label)。label 是命中的那层外观名，用于写 XML 注释。"""
    direct = None
    try:
        direct = occ.appearance
    except Exception:
        direct = None
    rgba = color_of(direct)
    if rgba:
        return rgba, direct.name

    # occurrence 未覆盖时，按体积最大的 body 取色
    best = None
    try:
        bodies = occ.component.bRepBodies
        for i in range(bodies.count):
            body = bodies.item(i)
            body_rgba = color_of(body.appearance)
            if body_rgba is None:
                continue
            try:
                volume = body.volume
            except Exception:
                volume = 0.0
            if best is None or volume > best[0]:
                best = (volume, body_rgba, body.appearance.name)
    except Exception:
        best = None
    if best is not None:
        return best[1], best[2]

    # 组件级外观
    try:
        component_appearance = occ.component.appearance
    except Exception:
        component_appearance = None
    rgba = color_of(component_appearance)
    if rgba:
        return rgba, component_appearance.name

    return DEFAULT_RGBA, 'default'


def material_name(rgba):
    """用 #RRGGBB 生成材质名，天然去重且是合法 ASCII。"""
    r = int(round(rgba[0] * 255))
    g = int(round(rgba[1] * 255))
    b = int(round(rgba[2] * 255))
    return 'mat_%02x%02x%02x' % (r, g, b)


# 相近颜色的合并阈值（单通道 0-1）。0.10 ≈ 25/255：钢 160、铝 137、兜底 178
# 这三种灰之间的差异都小于它，会并成一个材质，肉眼看不出区别；而白、橙、红、
# 蓝与灰之间的差远大于它，不会被误并。
MERGE_TOLERANCE = 0.10


def _cluster_colors(entries):
    """把相近颜色合并。entries 为 [(rgba, label)]，返回 {原 rgba: (rgba, label)}。

    以出现次数为准挑代表色：次数相同时保留先出现的那个，这样材质名稳定，
    重新导出不会因为遍历顺序变化而漂移。
    """
    counts = {}
    labels = {}
    order = []
    for rgba, label in entries:
        key = tuple(round(c, 6) for c in rgba)
        if key not in counts:
            counts[key] = 0
            labels[key] = label
            order.append(key)
        counts[key] += 1

    clusters = []  # [(代表色, 标签, 计数)]
    mapping = {}
    for key in sorted(order, key=lambda k: (-counts[k], order.index(k))):
        target = None
        for cluster in clusters:
            if max(abs(a - b) for a, b in zip(key[:3], cluster[0][:3])) <= MERGE_TOLERANCE:
                target = cluster
                break
        if target is None:
            target = [key, labels[key], 0]
            clusters.append(target)
        target[2] += counts[key]
        mapping[key] = target
    return mapping


def make_appearance_dict(root):
    """构建 {link 名: {material, rgba, label}}。

    键与 ``Link.make_inertial_dict`` 保持一致：根 occurrence 用 ``base_link``，
    其余用清洗后的 occurrence 名，这样 Write 里可以直接按 link 名查。
    """
    utils.set_reference_base(root)
    raw = []
    names = []
    for occ in root.allOccurrences:
        try:
            if occ.bRepBodies.count == 0:
                continue
        except Exception:
            pass
        name = utils.link_name_of(occ)
        rgba, label = resolve_color(occ)
        names.append((name, tuple(round(c, 6) for c in rgba)))
        raw.append((rgba, label))

    mapping = _cluster_colors(raw)

    result = {}
    for name, key in names:
        representative, label = mapping[key][0], mapping[key][1]
        result[name] = {
            'material': material_name(representative),
            'rgba': representative,
            'label': label,
        }
    return result

