"""Semantic room map, zone metadata, and spatial helpers for end_of_term_house."""

from dataclasses import dataclass
import math
from typing import Dict, List, Optional, Tuple


@dataclass(frozen=True)
class RoomSpec:
    room_id: int
    en_name: str
    zh_name: str
    x: float
    y: float
    yaw: float
    zones: Tuple[str, ...]
    aliases: Tuple[str, ...]


# Safe navigable bounding box inside end_of_term_house.world
MAP_BOUNDS = {
    'x_min': -7.0,
    'x_max': 7.0,
    'y_min': -4.7,
    'y_max': 5.0,
}

# Verified coordinates synchronized with src/end_of_term_navigation.cpp
ROOMS: Dict[int, RoomSpec] = {
    1: RoomSpec(
        room_id=1,
        en_name='Storage',
        zh_name='左下儲藏室',
        x=-6.30,
        y=-2.20,
        yaw=0.00,
        zones=('west', 'south', 'indoor'),
        aliases=('儲藏室', '倉庫', '雜物間', '左下儲藏室', 'storage'),
    ),
    2: RoomSpec(
        room_id=2,
        en_name='Bedroom',
        zh_name='左上臥室',
        x=-6.10,
        y=3.00,
        yaw=0.00,
        zones=('west', 'north', 'indoor'),
        aliases=('臥室', '房間', '睡覺的地方', '寢室', '左上臥室', 'bedroom'),
    ),
    3: RoomSpec(
        room_id=3,
        en_name='Living North',
        zh_name='客廳北側',
        x=-2.60,
        y=4.00,
        yaw=0.00,
        zones=('north', 'living', 'indoor'),
        aliases=('客廳北側', '北側客廳', '客廳上面', 'living north'),
    ),
    4: RoomSpec(
        room_id=4,
        en_name='East Hall',
        zh_name='右上大廳',
        x=6.30,
        y=2.00,
        yaw=3.14,
        zones=('east', 'north', 'indoor'),
        aliases=('大廳', '右上大廳', '東側大廳', 'east hall', 'hall'),
    ),
    5: RoomSpec(
        room_id=5,
        en_name='Study',
        zh_name='中央書房',
        x=1.10,
        y=3.20,
        yaw=-1.57,
        zones=('north', 'center', 'indoor'),
        aliases=('書房', '中央書房', '辦公室', '讀書房', 'study'),
    ),
    6: RoomSpec(
        room_id=6,
        en_name='Dining',
        zh_name='右下餐廳',
        x=5.80,
        y=-1.30,
        yaw=-1.57,
        zones=('east', 'south', 'indoor'),
        aliases=('餐廳', '右下餐廳', '吃飯的地方', '飯廳', '廚房', '用餐區', 'dining'),
    ),
    7: RoomSpec(
        room_id=7,
        en_name='Courtyard East',
        zh_name='東南庭院',
        x=2.80,
        y=-2.80,
        yaw=3.14,
        zones=('south', 'east', 'courtyard', 'outdoor'),
        aliases=('東南庭院', '東庭院', '右下庭院', 'courtyard east'),
    ),
    8: RoomSpec(
        room_id=8,
        en_name='Courtyard West',
        zh_name='西南庭院',
        x=-2.20,
        y=-3.60,
        yaw=0.00,
        zones=('south', 'west', 'courtyard', 'outdoor'),
        aliases=('西南庭院', '西庭院', '左下庭院', 'courtyard west'),
    ),
    9: RoomSpec(
        room_id=9,
        en_name='Living Hub',
        zh_name='客廳起點',
        x=-3.00,
        y=1.00,
        yaw=0.00,
        zones=('center', 'west', 'living', 'indoor'),
        aliases=('客廳起點', '客廳', '起點', '原點', '出發點', '回家', '基地', 'living hub'),
    ),
}

ZONE_SYNONYMS: Dict[str, str] = {
    'all': 'all',
    '全部': 'all',
    '全屋': 'all',
    '庭院': 'courtyard',
    '院子': 'courtyard',
    '戶外': 'outdoor',
    '室外': 'outdoor',
    'courtyard': 'courtyard',
    'outdoor': 'outdoor',
    '室內': 'indoor',
    'indoor': 'indoor',
    '北': 'north',
    '北側': 'north',
    '北方': 'north',
    '上方': 'north',
    '上面': 'north',
    'north': 'north',
    '南': 'south',
    '南側': 'south',
    '南方': 'south',
    '下方': 'south',
    '下面': 'south',
    'south': 'south',
    '東': 'east',
    '東側': 'east',
    '東方': 'east',
    '右側': 'east',
    'east': 'east',
    '西': 'west',
    '西側': 'west',
    '西方': 'west',
    '左側': 'west',
    'west': 'west',
    '客廳': 'living',
    'living': 'living',
}


def get_room(room_id: int) -> Optional[RoomSpec]:
    return ROOMS.get(int(room_id))


def normalize_zone(zone: Optional[str]) -> str:
    if not zone:
        return 'all'
    key = zone.strip().lower()
    if key in ZONE_SYNONYMS:
        return ZONE_SYNONYMS[key]
    for alias, canonical in ZONE_SYNONYMS.items():
        if alias in key:
            return canonical
    return 'all'


def resolve_zone_rooms(zone: Optional[str]) -> List[RoomSpec]:
    canonical = normalize_zone(zone)
    if canonical == 'all':
        return list(ROOMS.values())
    matched = [r for r in ROOMS.values() if canonical in r.zones]
    return matched if matched else list(ROOMS.values())


def rank_rooms_by_distance(x: float, y: float, zone: Optional[str] = None) -> List[dict]:
    candidates = resolve_zone_rooms(zone)
    ranked = []
    for r in candidates:
        dist = math.hypot(r.x - x, r.y - y)
        ranked.append({
            'room_id': r.room_id,
            'name': f'{r.zh_name} ({r.en_name})',
            'x': r.x,
            'y': r.y,
            'distance_m': round(dist, 2),
        })
    ranked.sort(key=lambda item: item['distance_m'])
    return ranked


def is_pose_in_bounds(x: float, y: float) -> bool:
    return (
        MAP_BOUNDS['x_min'] <= x <= MAP_BOUNDS['x_max']
        and MAP_BOUNDS['y_min'] <= y <= MAP_BOUNDS['y_max']
    )
