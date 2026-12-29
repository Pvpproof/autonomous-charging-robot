"""In-memory exercise of the stationary camera packet and both consumers."""
from unittest import TestCase
from unittest.mock import patch
from patches.jetson.charging_socket_vision.test_vision_1217.view_signal import ViewFeed
from test_camera_handoff import transform
from stable_pose_selection import LIVE_CHECK, observation_group
from view_scan import ScanGate


def frame(i,kind='pose',box=(173,226,226,180),panel=True):
    at=100.+i*.1
    feed=ViewFeed.__new__(ViewFeed)
    feed.phase,feed.scan,feed.panel_test=2,True,panel
    row=dict(at=at,pair_at=at,number=[i,i],scan=True,phase=2,coverage=True,clear=True,processed=False)
    feed.recent,feed.pair_at,feed._publish=[row],at,lambda:None
    diag=dict(segmentation_method='frame_edges_merged',segmentation_reason='selected',
              status='full_geometry: ok',acquisition_time=at+100.,bbox_xywh=box,
              display_T=transform(.1*i))
    if kind=='pending':
        diag.update(status='candidate: pending_confirmation',
                    diagnostics_deferred_for_confirmation=True,
                    filtered_cloud_pose_source='UNCONFIRMED_candidate',
                    registration_T=transform(.1*i), quality={'valid':True})
    elif kind=='reproject':
        diag.update(status='invalid: icp_reprojection_inverted_mouth_curvature',
                    profile_trace=dict(projected_reason='d_profile_and_recess'))
    elif kind!='pose':
        diag.update(status='invalid: no_contour_or_insufficient_raw_depth',
                    segmentation_reason='inverted_mouth_curvature' if kind=='gap' else kind)
    feed.write(None,None,None,diag,at,None,None,kind=='pose')
    return row


def lock(rows):
    g=ScanGate('unused','offline')
    g.phase=2
    g.results.extend(rows)
    with patch('view_scan.time.monotonic',return_value=rows[-1]['at']+.05):
        return g.locked(99.,by_frames=True)


class RimConsensus(TestCase):
    def test_alternating_isolated_gaps_are_not_measurements(self):
        bad={3,5,7,9}
        rows=[frame(i,'gap' if i in bad else 'pose') for i in range(11)]
        self.assertIsNone(lock(rows[:-1]))
        g=lock(rows)['group']
        self.assertEqual([r['number'][0] for r in g],[0,1,2,4,6,8,10])
        self.assertTrue(all(rows[i]['full'] is None and not rows[i]['depth_gap'] for i in bad))

    def test_reprojection_and_latest_pair(self):
        rows=[frame(i,'reproject' if i==6 else 'pose') for i in range(8)]
        self.assertEqual(len(lock(rows)['group']),7)
        group,gaps=observation_group(rows,100.5,LIVE_CHECK)
        self.assertEqual((group,gaps),([rows[5],rows[7]],1))
        self.assertFalse(observation_group(rows[:-1],100.,LIVE_CHECK)[0])

    def test_consecutive_gaps_must_keep_the_outline(self):
        rows=[frame(i,'gap' if i in (3,4) else 'pose') for i in range(9)]
        self.assertEqual([r['number'][0] for r in lock(rows)['group']], [0,1,2,5,6,7,8])
        for i in (3,4):
            old=rows[i]
            rows[i]=dict(old,rim_gap=False,depth_gap=True,rim_box=None)
            self.assertIsNone(lock(rows))
            rows[i]=old

    def test_pending_is_a_veto_only(self):
        pattern=['pose','pose','gap','gap','gap','pending','gap','pose',
                 'gap','gap','pose','pose','pose','reproject','gap','pose']
        rows=[frame(i,k) for i,k in enumerate(pattern)]
        self.assertTrue(rows[5]['pending'])
        self.assertIsNone(rows[5]['full'])
        self.assertIsNone(lock(rows[:-1]))
        self.assertEqual([r['number'][0] for r in lock(rows)['group']], [0,1,7,10,11,12,15])
        for mat in (None,transform(3.1),transform(.5,3.1),[1,2,3]):
            rows[5]['pending_check']=mat
            self.assertIsNone(lock(rows))
        self.assertNotIn('pending_check',frame(5,'pending',panel=False))

    def test_recent_real_pair_required_after_a_run_of_gaps(self):
        rows=[frame(i,k) for i,k in enumerate(('pose','gap','reproject','gap','pose'))]
        self.assertFalse(observation_group(rows[:-1],100.,LIVE_CHECK)[0])
        self.assertEqual(observation_group(rows,100.,LIVE_CHECK),([rows[0],rows[4]],3))
        rows[2]['coverage']=False
        self.assertFalse(observation_group(rows,100.,LIVE_CHECK)[0])

    def test_same_location_and_size_are_required(self):
        for i in (2,3,4):
            for box in (None,(192,226,226,180),(173,226,226,200)):
                rows=[frame(j,'gap' if j==3 else 'pose') for j in range(8)]
                rows[i]=frame(i,'gap' if i==3 else 'pose',box)
                self.assertIsNone(lock(rows))

    def test_bad_evidence_or_real_pose_change_blocks(self):
        for change in (dict(coverage=False),dict(clear=False),dict(number=[2,2]),
                       dict(phase=0),dict(pending=True),dict(pair_at=100.),dict(acquisition_time=199.)):
            rows=[frame(i,'gap' if i==3 else 'pose') for i in range(8)]
            rows[3].update(change)
            self.assertIsNone(lock(rows))
        for pose in (transform(5.),transform(0.,4.)):
            rows=[frame(i,'gap' if i==3 else 'pose') for i in range(8)]
            rows[4]['full']=pose
            self.assertIsNone(lock(rows))

    def test_ambiguous_or_non_panel_path_unchanged(self):
        for kind in ('ambiguous_visual_regions','ambiguous_depth_regions','missing_signed_d_profile'):
            self.assertNotIn('rim_gap',frame(3,kind))
        self.assertNotIn('rim_gap',frame(3,'gap',panel=False))

    def test_long_source_gap_is_a_stream_break(self):
        rows=[frame(i,'gap' if i==3 else 'pose') for i in range(8)]
        for i,r in enumerate(rows[3:]):
            for key in ('at','pair_at','acquisition_time'):
                r[key]+=.32 if i==0 else .64
        self.assertIsNone(lock(rows))
