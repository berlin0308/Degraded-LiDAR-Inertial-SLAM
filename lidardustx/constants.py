"""LiDARDustX semantic class IDs (official README)."""

# id -> name
SEMANTIC_ID_TO_NAME = {
    0: "Ignore",
    1: "Ground",
    2: "Wall",
    3: "ArtificialWall",
    4: "Mountain",
    5: "Tree",
    6: "Grass",
    7: "VerticalObstacle",
    8: "StaticObstacle",
    9: "Dust",
    10: "Noise",
    11: "Rainwater",
    12: "Car",
    13: "Truck",
    14: "EngineeringVehicle",
    15: "Bus",
    16: "Pickup",
    17: "Pedestrian",
    18: "Rider",
    19: "Tricycle",
    20: "Bicycle",
    21: "Construction",
    22: "Trailer",
    23: "Wire",
    24: "Animal",
    25: "Unknown",
    26: "Stone",
    27: "Mound",
    28: "Panel",
}

# Top-level folders in the released archive (README).
# Expected on-disk layout: <root>/<SENSOR>/<sequence_name>/*.{bin,label,txt}
# Frame stem is shared by the three extensions (e.g. frame_000000.bin).
SENSOR_SUBDIRS = ("ls128", "ls64", "ly150", "ly300", "m1", "ouster")
