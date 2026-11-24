#!/usr/bin/env python

"""
Compatibility helpers for legacy packages that still expect NumPy 1.x aliases.
"""

import numpy as np


def _maximum_sctype(t):
    dtype = np.dtype(t)
    if np.issubdtype(dtype, np.floating):
        return np.longdouble
    if np.issubdtype(dtype, np.complexfloating):
        return np.clongdouble
    if np.issubdtype(dtype, np.signedinteger):
        return np.int64
    if np.issubdtype(dtype, np.unsignedinteger):
        return np.uint64
    return dtype.type


if not hasattr(np, "float"):
    np.float = float

if not hasattr(np, "maximum_sctype"):
    np.maximum_sctype = _maximum_sctype
