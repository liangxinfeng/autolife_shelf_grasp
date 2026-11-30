import numpy as np
from autolife_shelf_grasp_306.navigation.operation_docking import transform_product


def test_old_neighbours_do_not_follow_target_to_docking_pose():
    product={'name':'cup','observed_neighbours_torso':[[0.,0.,0.]]}
    assert transform_product(product,np.eye(4))=={'name':'cup'}
    assert 'observed_neighbours_torso' in product
