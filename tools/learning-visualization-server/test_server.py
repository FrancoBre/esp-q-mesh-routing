import tempfile
import unittest
from pathlib import Path

import server


class ResetEndpointTests(unittest.TestCase):
    def setUp(self):
        self.original_log_file = server.LOG_FILE
        self.temp_dir = tempfile.TemporaryDirectory()
        server.LOG_FILE = Path(self.temp_dir.name) / 'received_data.log'
        server.state = server.SessionState()
        server.sse_listeners.clear()
        self.client = server.app.test_client()

    def tearDown(self):
        server.LOG_FILE = self.original_log_file
        self.temp_dir.cleanup()

    def test_log_path_is_anchored_to_server_directory(self):
        self.assertEqual(
            self.original_log_file.parent,
            Path(server.__file__).resolve().parent,
        )

    def test_local_reset_clears_file_and_memory(self):
        event = {
            'current_packet_id': 1,
            'current_node_id': '2',
            'q_table': {'1': {'2': 0.5}},
            'packets': [{'packet_id': 1, 'steps': []}],
        }
        self.assertEqual(self.client.post('/data', json=event).status_code, 200)
        self.assertEqual(server.state.to_api_state()['total_packets'], 1)
        self.assertGreater(server.LOG_FILE.stat().st_size, 0)

        response = self.client.post('/api/reset')

        self.assertEqual(response.status_code, 200)
        self.assertEqual(server.state.to_api_state()['total_packets'], 0)
        self.assertEqual(server.LOG_FILE.read_text(), '')

    def test_remote_reset_is_rejected(self):
        response = self.client.post(
            '/api/reset',
            environ_base={'REMOTE_ADDR': '192.0.2.10'},
        )
        self.assertEqual(response.status_code, 403)

    def test_health_check_is_lightweight(self):
        response = self.client.get('/api/health')

        self.assertEqual(response.status_code, 200)
        self.assertEqual(response.get_json(), {'status': 'ok'})

    def test_dashboard_uses_bundled_plotly(self):
        page = self.client.get('/').get_data(as_text=True)

        self.assertIn('/static/plotly-2.35.2.min.js', page)
        self.assertNotIn('cdn.plot.ly', page)

    def test_state_uses_actual_node_ids_without_letter_labels(self):
        event = {
            'current_packet_id': 1,
            'current_node_id': '2133681206',
            'q_table': {'434960473': {'2133681206': 0.5}},
            'packets': [{
                'packet_id': 1,
                'steps': [{
                    'node_from': '434960473',
                    'node_to': '2133681206',
                }],
            }],
        }

        self.assertEqual(self.client.post('/data', json=event).status_code, 200)
        api_state = self.client.get('/api/state').get_json()

        self.assertEqual(api_state['nodes'], ['2133681206', '434960473'])
        self.assertNotIn('node_labels', api_state)
        self.assertEqual(
            server.path_to_str(api_state['packets'][0]['steps']),
            '434960473 -> 2133681206',
        )

    def test_heatmap_forces_numeric_looking_ids_onto_category_axes(self):
        page = self.client.get('/').get_data(as_text=True)

        self.assertEqual(page.count("type: 'category'"), 2)
        self.assertEqual(page.count("categoryarray: nodes"), 2)
        self.assertIn('automargin: true', page)


if __name__ == '__main__':
    unittest.main()
