import numpy as np


def normalize_vector(vector):
    norm = np.linalg.norm(vector)
    if norm < 1e-12:
        return np.zeros_like(vector)
    return vector / norm


def moving_average(vector, moving_average_queue, limit):
    moving_average_queue.append(vector)
    if len(moving_average_queue) > limit:
        moving_average_queue.pop(0)
    mean_vector = np.mean(moving_average_queue, axis=0)
    return mean_vector


def get_distance(start_vector, end_vector):
    return np.linalg.norm(end_vector - start_vector)


def linear_transform(curr_val, source_bound, target_bound):
    multiplier = (target_bound[1] - target_bound[0]) / (source_bound[1] - source_bound[0])
    target_val = ((curr_val - source_bound[0]) * multiplier) + target_bound[0]
    return target_val


def calculate_angle(coord_1, coord_2, coord_3):
    vector_1 = coord_2 - coord_1
    vector_2 = coord_3 - coord_2
    inner_product = np.inner(vector_1, vector_2)
    norm = np.linalg.norm(vector_1) * np.linalg.norm(vector_2)
    angle = np.arccos(np.clip(inner_product / norm, -1.0, 1.0))
    return angle
