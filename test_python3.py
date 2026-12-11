"""Migration regression checks. Run from the repository root."""
import importlib
import os
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parent
os.environ.setdefault('SDL_VIDEODRIVER', 'dummy')
os.environ.setdefault('SDL_AUDIODRIVER', 'dummy')
sys.path.insert(0, str(ROOT / 'src'))
os.chdir(ROOT / 'src')


def child_write(queue):
    queue.write('child message')


class Python3MigrationTests(unittest.TestCase):
    def test_imports(self):
        for folder in ['agents', 'global_planners', 'local_planners',
                       'multiagent_global_planners', 'representation',
                       'setup_environment', 'task_managers', 'template']:
            for path in (ROOT / 'src' / folder).glob('*.py'):
                importlib.import_module(folder + '.' + path.stem)

    def test_grid_indices_and_flood_fill(self):
        from representation.gridmap import GridMap
        from representation.gridmap_a import GridmapWithNeighbors
        grid = GridmapWithNeighbors(GridMap(5, 5, 2))
        indices = grid.available_index_list()
        self.assertTrue(indices)
        self.assertTrue(all(isinstance(i, int) for i in indices))
        self.assertIn(6, indices)
        self.assertIn((2, 2), grid.available_list_from_location((1, 1)))

    def test_priority_ties(self):
        from geometry import Point
        from global_planners.sample_global_planner import PriorityQueue
        queue = PriorityQueue()
        first, second = Point(0, 0), Point(1, 1)
        queue.put([first], 1)
        queue.put([second], 1)
        self.assertIs(queue.get()[0], first)
        self.assertEqual(queue.get_pair(), (1, [second]))

    def test_protobuf_bytes(self):
        from protocol.data_book_pb2 import Agent
        original = Agent(id=4)
        original.position.x = 1.25
        data = original.SerializeToString()
        self.assertIsInstance(data, bytes)
        result = Agent()
        result.ParseFromString(data)
        self.assertEqual(result, original)

    def test_controller_and_spawn_queue(self):
        from multiprocessing import get_context
        from control import ControlApp, RedirectQueue
        queue = RedirectQueue()
        child = get_context('spawn').Process(target=child_write, args=(queue,))
        try:
            child.start()
            self.assertEqual(queue.get(timeout=30)[1], 'child message')
            child.join(timeout=30)
            self.assertEqual(child.exitcode, 0)
        finally:
            if child.is_alive():
                child.terminate()
                child.join()
            queue.close()
            queue.join_thread()
        app = ControlApp()
        try:
            self.assertIsInstance(app.complete_new('', 'new --gp ', 9, 9), list)
        finally:
            app.do_quit('')
            app.in_q.close()
            app.in_q.join_thread()

    def test_visualisation_frames(self):
        import pygame
        import simulator
        from unittest.mock import patch
        config = Path('config.json')
        original = config.read_bytes()
        calls = [0]
        def events():
            calls[0] += 1
            if calls[0] >= 3:
                return [pygame.event.Event(pygame.KEYDOWN, key=pygame.K_q)]
            return []
        try:
            simulator.Simulator.step_counter = 0
            args = simulator.create_cmd_parser().parse_args([])
            with patch.object(pygame.event, 'get', events):
                simulator.start_simulator(args)
            self.assertGreaterEqual(calls[0], 3)
        finally:
            config.write_bytes(original)
            pygame.quit()


if __name__ == '__main__':
    unittest.main(verbosity=2)
