"""Local DDS schema; keep the vendor SDK snapshot unchanged.

Field order/types match the official Unitree SDK2 VoxelMapCompressed_.hpp:
https://github.com/unitreerobotics/unitree_sdk2/blob/main/include/unitree/idl/go2/VoxelMapCompressed_.hpp
Live DDS matching is pending while the robot is offline.
"""
from dataclasses import dataclass
import cyclonedds.idl as idl
import cyclonedds.idl.annotations as annotate
import cyclonedds.idl.types as types


@dataclass
@annotate.final
@annotate.autoid('sequential')
class VoxelMapCompressed_(idl.IdlStruct, typename='unitree_go.msg.dds_.VoxelMapCompressed_'):
    stamp: types.float64
    frame_id: str
    resolution: types.float64
    origin: types.array[types.float64, 3]
    width: types.array[types.uint16, 3]
    src_size: types.uint64
    data: types.sequence[types.uint8]
