"""Local-only recorder tests. No existing service, device, or production config writes."""
import http.client
import json
from pathlib import Path
import threading
import unittest
from unittest.mock import patch

from handlink import bus, experiment, experiment_review, service


class ExperimentTest(unittest.TestCase):
    def setUp(self):
        tmp = service._SimDirectory('handlink-experiment-test-')
        self.addCleanup(tmp.cleanup)
        work = Path(tmp.name)
        self.app = service.App(bus.open_sim(), workdir=work, root=work/'data')
        self.addCleanup(self.app.bus.close)
        self.addCleanup(self.app.close_arm)
        self.root = self.app.experiment.root
        self.server = service.make_server(self.app, port=0)
        self.addCleanup(self.server.server_close)
        threading.Thread(target=self.server.serve_forever, args=(.02,), daemon=True).start()
        self.addCleanup(self.server.shutdown)

    def api(self, path, body=None, status=200, **headers):
        c = http.client.HTTPConnection(*self.server.server_address, timeout=8)
        try:
            c.request('GET' if body is None else 'POST', path, None if body is None else json.dumps(body),
                      {'Content-Type': 'application/json', **headers})
            r = c.getresponse()
            raw = r.read().decode()
            self.assertEqual(status, r.status, raw[:256])
            return json.loads(raw) if r.getheader('Content-Type').startswith('application/json') else raw
        finally:
            c.close()

    def test_manual_click_rejection_and_privacy(self):
        for path in ('/demo', '/arm3d', '/camera', '/trace', '/vision', '/sim/debug'):
            self.assertIn('/experiment/', self.api(path))
        self.assertFalse(self.api('/experiment/status')['active'])
        self.api('/experiment/start', {}, 403, Origin='https://other.invalid')
        self.assertFalse(self.root.exists())
        sid = self.api('/experiment/start', {})['id']
        self.api('/experiment/start', {}, 409)
        self.api('/experiment/stop', {'id':'stale'}, 409)
        self.assertTrue(self.api('/experiment/status')['active'])
        self.api('/teach/corner', {'pose':[1, 2, 3, 0, 0, 0], 'preview_token':'SENSITIVE'}, 422,
                 **{'X-Experiment-Action':'click1'})
        self.api('/experiment/events', {'id':sid, 'events':[
            dict(kind='click', action='click1', target='btnTeachCorner', page='/arm3d', at_ms=42),
            dict(kind='click', action='click2', target='btnTeachSolve', text='SENSITIVE', value='SENSITIVE')]})
        result = self.api('/experiment/stop', {'id':sid})
        self.assertFalse(result['active'])
        self.assertTrue(result['ok'], result)
        self.api('/experiment/events', {'id':sid, 'events':[]}, 400)
        folder = experiment_review.latest(self.root)
        report = experiment_review.review(folder, action='click1')
        self.assertEqual(report['recent_issues'][0]['button'], 'btnTeachCorner')
        self.assertEqual(report['clicks_without_linked_request'][0]['action'], 'click2')
        self.assertEqual(report['events']['teach.upright'], 1)
        self.assertNotIn('SENSITIVE', (folder/'events.jsonl').read_text(encoding='utf-8'))
        meta = json.loads((folder/'session.json').read_text(encoding='utf-8'))
        self.assertIn('after', meta)
        self.assertNotIn('error', meta['before']['area'])
        self.assertEqual(meta['before']['hand'], 'sim')

    def test_virtual_controller_to_export(self):
        session = self.api('/sim/enter', {})
        sid = self.api('/experiment/sim/start', {})['id']
        self.assertFalse(self.api('/experiment/status')['active'])
        self.api('/sim/api/arm/enable', {'on':True}, **{'X-Handlink-Sim-Epoch':session['epoch'],
                                                       'X-Experiment-Action':'enable1'})
        result = self.api('/experiment/sim/stop', {'id':sid})
        self.assertTrue(result['ok'], result)
        self.assertGreater(result['frames'], 0)
        folder = self.root/sid
        report = experiment_review.review(folder, export=True, action='enable1')
        self.assertEqual(report['frames'], {'sim':result['frames']})
        self.assertEqual(report['state'], 'closed')
        self.assertGreater(report['events']['devices'], 0)
        chain = {e['kind'] for e in report['action_events']}
        self.assertTrue({'command.send','command.reply','http.input','http.response'} <= chain, chain)
        rows = [json.loads(line) for line in (folder/'samples.jsonl').read_text().splitlines()]
        self.assertEqual(len(rows), result['frames'])
        self.assertIn('CurrentCommandId', rows[0]['feedback'])
        self.assertIsNone(rows[0]['label'])
        with (folder/'feedback.bin').open('ab') as f:
            f.write(b'partial')
        with (folder/'events.jsonl').open('ab') as f:
            f.write(b'{')
        report = experiment_review.review(folder)
        self.assertEqual(report['quality']['partial_bytes'], 7)
        self.assertEqual(report['quality']['invalid_lines'], 1)

    def test_disk_failure_does_not_disable_retry(self):
        rec = self.app.experiment
        with patch('handlink.experiment.shutil.disk_usage', side_effect=OSError('disk error')):
            state = rec.start()
            self.assertFalse(state['active'])
            self.assertIn('disk error', state['error'])
            rec.current.thread.join(1)
        state = rec.start()
        self.assertTrue(state['active'])
        rec.event('feed.disconnected', error='offline')
        rec.event('feed.connected')
        rec.close()
        folder = self.root/state['id']
        self.assertEqual(experiment_review.review(folder)['events']['feed.connected'], 1)
        self.assertEqual(json.loads((folder/'session.json').read_text(encoding='utf-8'))['reason'], 'shutdown')

    def test_writes_are_bounded_and_old_context_is_not_reused(self):
        rec = self.app.experiment
        rec.start()
        rec.begin('/arm/action', 'action1')
        with patch.object(rec.current.items, 'put_nowait', side_effect=experiment.queue.Full):
            rec.event('test')
        self.assertEqual(rec.status()['dropped'], 1)
        rec.close()
        sid = rec.start()['id']
        rec.event('old.response')
        rec.close()
        self.assertNotIn('old.response', experiment_review.review(self.root/sid)['events'])

    def test_missing_reply_and_feedback_gap_are_not_success_labels(self):
        rec = self.app.experiment
        sid = rec.start()['id']
        rec.event('arm.feedback', live=True)
        rec.event('arm.feedback', live=False)
        rec.event('command.send', attempt_id='1:1')
        rec.browser(sid, [dict(kind='dropped', count=2)])
        rec.close()
        report = experiment_review.review(self.root/sid)
        self.assertEqual(report['quality']['commands_missing_result'], 1)
        self.assertEqual(report['quality']['feedback_interruptions'], 1)
        self.assertEqual(report['quality']['browser_lost'], 2)
        self.assertTrue(report['quality']['no_arm_feedback'])
