#!/usr/bin/env python

"""PointCloud2 helpers that do not depend on the CARLA Python API."""

import numpy

from sensor_msgs.msg import PointCloud2, PointField


_DATATYPE_SIZES = {
    PointField.INT8: 1,
    PointField.UINT8: 1,
    PointField.INT16: 2,
    PointField.UINT16: 2,
    PointField.INT32: 4,
    PointField.UINT32: 4,
    PointField.FLOAT32: 4,
    PointField.FLOAT64: 8,
}


def create_cloud_from_numpy(header, fields, points):
    """Create a packed PointCloud2 directly from a contiguous NumPy array."""
    array = numpy.asarray(points)
    if array.ndim != 2:
        raise ValueError("points must be a two-dimensional NumPy array")
    if array.dtype != numpy.dtype(numpy.float32):
        raise ValueError("fast PointCloud2 path requires a float32 array")
    try:
        point_step = max(
            field.offset + _DATATYPE_SIZES[field.datatype] * field.count
            for field in fields
        )
    except (KeyError, ValueError) as error:
        raise ValueError("unsupported or empty PointCloud2 field layout") from error
    if array.shape[1] * array.dtype.itemsize != point_step:
        raise ValueError(
            "NumPy row size does not match the PointCloud2 field layout"
        )
    if not array.flags.c_contiguous:
        array = numpy.ascontiguousarray(array)

    return PointCloud2(
        header=header,
        height=1,
        width=len(array),
        is_dense=False,
        is_bigendian=False,
        fields=fields,
        point_step=point_step,
        row_step=point_step * len(array),
        data=array.tobytes(order="C"),
    )
