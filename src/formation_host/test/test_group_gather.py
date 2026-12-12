import itertools
import math
import unittest
import numpy as np
from formation_host.group_gather_core import partition, separated_centers

class Groups(unittest.TestCase):
    def test_fixed_capacity_and_optimum(self):
        p=np.array([(0,0),(10,0),(0,1),(10,1),(0,2),(10,2)])
        groups=partition(p,'fixed_sizes',[3,3],2)
        self.assertEqual(groups,[[0,2,4],[1,3,5]])
        self.assertRaises(ValueError,partition,p,'fixed_sizes',[2,3],2)

    def test_kmeans_empty_cluster_repair(self):
        groups=partition([(0,0)]*6,'kmeans',[],3)
        self.assertEqual(sorted(i for g in groups for i in g),list(range(6)))
        self.assertTrue(all(groups))

    def test_center_constraint_and_joint_optimum(self):
        grid=np.zeros((7,7),dtype=int)
        result=separated_centers(grid,1,[(2,3),(4,3)],[[0],[1]],.1,.1,4.,1.)
        self.assertGreaterEqual(math.dist(result[0][1:],result[1][1:]),4.)
        # On this obstacle-free grid, travel costs are octile distances.
        def cost(x,y,a,b):
            dx,dy=abs(x-a),abs(y-b)
            return max(dx,dy)+(math.sqrt(2)-1)*min(dx,dy)
        optimum=min(cost(x,y,2,3)+cost(a,b,4,3)
                    for x,y,a,b in itertools.product(range(7),repeat=4)
                    if math.hypot(x-a,y-b)>=4.)
        self.assertAlmostEqual(sum(v[0] for v in result),optimum)
        self.assertRaises(ValueError,separated_centers,grid,1,[(2,3),(4,3)],[[0],[1]],.1,.1,100.,1.)

    def test_disconnected_group_rejected(self):
        grid=np.zeros((9,9),dtype=int);grid[:,4]=100
        self.assertRaises(ValueError,separated_centers,grid,1,[(2,4),(6,4)],[[0,1]],.1,.1,2.,1.)

if __name__=='__main__': unittest.main()
