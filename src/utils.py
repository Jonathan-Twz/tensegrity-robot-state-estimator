import numpy as np

# have to be list, because dict is not ordered
cap_index_to_tendon_pairs = [
    # left short
    (0,4),
    (0,2),
    (2,4),
    # right short
    (1,5),
    (1,3),
    (3,5),
    # long
    (1,4),
    (0,3),
    (2,5)
]


cap_color = (
    (1, 0, 0),
    (0, 1, 0),
    (0, 0, 1),
    (1, 1, 0),
    (0, 1, 1), 
    (1, 0, 1)
)

##################################################################################
#  for 3bar.xml only, with 2 ground planes.
cap_name_to_geom_index = {
    's0': 3,
    's1': 4,
    's2': 6,
    's3': 7,
    's4': 9,
    's5': 10
}

geom_index_to_cap_name = {
    3: 's0',
    4: 's1',
    6: 's2',
    7: 's3',
    9: 's4',
    10: 's5'
}

cap_geom_index = [v for v in cap_name_to_geom_index.values()]
# [3,4,6,7,9,10]

obs_geom_index = [0, 1]

cap_geom_index_pairs = (
    (3,4),
    (6,7),
    (9,10)
)

cap_index_pairs = (
    (0,1),
    (2,3),
    (4,5)
)

base_idx = 2

##################################################################################
# for flat ground environment
cap_name_to_geom_index_flatground = {
    's0': 2,
    's1': 3,
    's2': 7,
    's3': 8,
    's4': 12,
    's5': 13
}

# for flat ground environment
geom_index_to_cap_name_flatground = {
    2: 's0',
    3: 's1',
    7: 's2',
    8: 's3',
    12: 's4',
    13: 's5'
}

cap_geom_index_flatground = [v for v in cap_name_to_geom_index_flatground.values()]
# [2,3,7,8,12,13]

obs_geom_index_flatground = [0]

cap_geom_index_pairs_flatground = (
    (2,3),
    (7,8),
    (12,13)
)

base_idx_flatground = 1

##################################################################################
# for downslope environment
cap_name_to_geom_index_downslope = {
    's0': 4,
    's1': 5,
    's2': 9,
    's3': 10,
    's4': 14,
    's5': 15
}

# for flat ground environment
geom_index_to_cap_name_downslope = {
    4: 's0',
    5: 's1',
    9: 's2',
    10: 's3',
    14: 's4',
    15: 's5'
}

cap_geom_index_downslope = [v for v in cap_name_to_geom_index_downslope.values()]
# [4,5,9,10,14,15]

obs_geom_index_downslope = [0, 1, 2]

cap_geom_index_pairs_downslope = (
    (4,5),
    (9,10),
    (14,15)
)

base_idx_downslope = 3

##################################################################################
# Valley environment

cap_name_to_geom_index_downslope = {
    's0': 6,
    's1': 7,
    's2': 11,
    's3': 12,
    's4': 16,
    's5': 17
}

# for flat ground environment
geom_index_to_cap_name_downslope = {
    6: 's0',
    7: 's1',
    11: 's2',
    12: 's3',
    16: 's4',
    17: 's5'
}

cap_geom_index_downslope = [v for v in cap_name_to_geom_index_downslope.values()]
# [6,7,11,12,16,17]

obs_geom_index_downslope = [0, 1, 2, 3, 4]

cap_geom_index_pairs_downslope = (
    (6,7),
    (11,12),
    (16,17)
)

base_idx_downslope = 5