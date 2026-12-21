import unittest
from modules.astar import astar_plan

class AStarTests(unittest.TestCase):
    def test_avoids_wall_gap(self):
        g=[[0]*5 for _ in range(5)]
        for y in range(4): g[y][2]=1
        p=astar_plan(g,(0,0),(4,0))
        self.assertTrue(p)
        self.assertEqual(p[0],(0,0)); self.assertEqual(p[-1],(4,0))
        self.assertTrue(all(g[y][x]==0 for x,y in p))
    def test_unreachable(self):
        self.assertEqual(astar_plan([[0,1,0]],(0,0),(2,0)),[])
    def test_invalid_endpoint(self):
        self.assertEqual(astar_plan([[1,0]],(0,0),(1,0)),[])

if __name__=='__main__': unittest.main()
