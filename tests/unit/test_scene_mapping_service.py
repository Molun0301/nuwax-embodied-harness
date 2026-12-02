"""新库中的语义证据、人工命名、采纳策略及在途取消行为。"""
from dataclasses import replace
from types import SimpleNamespace
from datetime import timedelta
import sqlite3
import threading
import time
import pytest

from contracts.base import utc_now
from contracts.geometry import Pose,Vector3
from contracts.scene_decision import SceneDecisionResult
from core.errors import GatewayError
from core.settings import SceneMappingConfig
from services.memory.semantic_map.scene_mapping import CATEGORIES
from tests.test_a2c_semantic_store import View,remember as basic_remember,new_memory,Backend
from services.memory.semantic_map.scene_mapping import SceneMappingService
from services.geometry.state import MapUpdate,OccupancyGrid
import numpy as np


@pytest.fixture
def setup(tmp_path):
    view=View()
    view.cells=np.full((60,60),100,dtype=np.int8)
    view.cells[5:55,5:55]=0
    view.latest_map=lambda:MapUpdate(OccupancyGrid(view.name,60,60,.1,0,0,'map',view.revision,view.cells.tobytes()),view.cells.tobytes())
    memory=new_memory(tmp_path,view);backend=Backend()
    service=SceneMappingService(memory_service=memory,geometry_state=view,backend=backend,
        config=SceneMappingConfig(enabled=True,auto_apply=False,model='test-model',min_evidence_views=2))
    try:yield SimpleNamespace(view=view,memory=memory,backend=backend,service=service,root=tmp_path)
    finally:service.close();memory.close()


def remember(setup,x=2,*,timestamp=None):
    entry=basic_remember(setup,x)
    updates={'pose':entry.pose.model_copy(update={'position':entry.pose.position.model_copy(update={'y':2})})}
    if timestamp is not None:
        updates['timestamp']=timestamp
        updates['pose']=updates['pose'].model_copy(update={'timestamp':timestamp})
        updates['metadata']={**entry.metadata,'frame_timestamp':timestamp.isoformat()}
    entry=entry.model_copy(update=updates)
    setup.memory.write(lambda store:store.put('memory',entry))
    return entry


def test_search_regions_match_graph_number_and_adopted_name(setup):
    setup.service.run_once(apply_labels=False)
    region, = setup.service.get_map()["regions"]
    setup.service.update_label(scene_space_id=region["scene_space_id"],
        map_name=setup.view.name, expected_revision=region["metadata"]["scene_revision"],
        label="厨房", requested_by="test")

    graph = setup.service.graph
    node, = graph.query(kinds=["region"])["nodes"]
    for selector in ("厨房", node["node_id"], node["properties"]["display_code"], 1):
        match, = graph.resolve_regions(selector)
        assert match.scene_space_id == node["node_id"]
    with pytest.raises(GatewayError) as error:
        graph.resolve_regions("R2")
    assert error.value.error_code == "scene_space_not_found"


def test_explicit_region_naming_and_review_use_committed_partition(setup):
    setup.service.run_once(apply_labels=False)
    graph = setup.service.graph.query(kinds=["region"])
    node, = graph["nodes"]
    setup.view.revision += 1
    saved = setup.service.update_label(scene_space_id=node["node_id"], map_name=setup.view.name,
        expected_revision=node["properties"]["scene_revision"], label="厨房", requested_by="test")
    assert saved.metadata["map_binding"] == graph["map_binding"]
    edited = setup.memory.review_scene_space(saved.scene_space_id, map_name=setup.view.name,
                                              primary_label="餐厅")
    resolved, = setup.service.graph.resolve_regions("餐厅")
    assert resolved.scene_space_id == edited.scene_space_id
    assert resolved.metadata["map_binding"] == graph["map_binding"]


def test_model_names_committed_region_while_live_grid_changes(setup):
    for x in (2, 3):
        remember(setup, x)

    def change_live_grid():
        setup.view.revision += 1
        setup.view.cells[10:50, 30] = 100

    setup.backend.winner = "kitchen"
    setup.backend.hook = change_live_grid
    result = setup.service.run_once(apply_labels=True)
    identity, = result["applied_ids"]
    space, = setup.service.graph.resolve_regions("茶水间")
    assert space.scene_space_id == identity
    assert space.metadata["map_binding"] == result["map_binding"]


def test_unknown_never_adopted(setup):
    memory, backend, service = setup.memory, setup.backend, setup.service
    backend.winner = "unknown"
    for x in (2, 3):
        remember(setup, x)
    result = service.run_once(apply_labels=True)
    assert not result["applied_ids"]
    assert result['counts'] == {'named':0, 'candidate':1, 'skipped':0, 'failed':0}
    assert '命名0；候选1' in result['summary']
    assert '类别不具体' in result['summary']

def test_user_label_during_model_is_not_overwritten(setup):
    memory, backend, service = setup.memory, setup.backend, setup.service
    for x in (2, 3):
        remember(setup, x)
    def rename():
        row = service.get_map()["regions"][0]
        service.update_label(scene_space_id=row["scene_space_id"], map_name="实验室",
            expected_revision=row["metadata"]["scene_revision"], label="会议室", requested_by="test")
    backend.hook = rename
    result = service.run_once(apply_labels=True)
    assert result["failures"][0]["code"] == "scene_revision_conflict"
    assert service.get_map()["regions"][0]["primary_label"] == "会议室"

def test_stop_and_bounded_single_worker_reject_late_result(setup):
    memory, backend, service = setup.memory, setup.backend, setup.service
    remember(setup)
    entered, release = threading.Event(), threading.Event()
    backend.hook = lambda: (entered.set(), release.wait(3))
    service.start()
    assert entered.wait(2)
    with pytest.raises(GatewayError) as busy:
        service.run_once()
    assert busy.value.error_code == "scene_mapping_busy"
    assert service.stop(wait_sec=.01)["stop_pending"]
    release.set()
    service.stop(wait_sec=2)
    assert not service.status()["running"]
    assert all(space.primary_label is None for space in memory.records("scene_space"))

def test_locate_reports_geometry_and_unknown(setup):
    memory, backend, service = setup.memory, setup.backend, setup.service
    service.run_once()
    assert service.locate()["status"] == "located"
    setup.view.position = replace(setup.view.position, x=20, y=20)
    assert service.locate()["status"] == "unknown"

def test_existing_review_name_is_also_protected(setup):
    memory, backend, service = setup.memory, setup.backend, setup.service
    service.run_once()
    row = service.get_map()["regions"][0]
    memory.review_scene_space(row["scene_space_id"], map_name="实验室", primary_label="用户命名")
    for x in (2, 3):
        remember(setup, x)
    service.run_once(apply_labels=True)
    assert service.get_map()["regions"][0]["primary_label"] == "用户命名"

def test_stop_also_fences_explicit_refresh(setup):
    memory, backend, service = setup.memory, setup.backend, setup.service
    remember(setup)
    backend.hook = lambda: service.stop(wait_sec=0)
    with pytest.raises(GatewayError) as stopped:
        service.run_once(apply_labels=True)
    assert stopped.value.error_code == "scene_mapping_stopped"
    assert all(space.primary_label is None for space in memory.records("scene_space"))

def test_unchanged_background_cycle_does_not_rewrite_region(setup):
    memory, backend, service = setup.memory, setup.backend, setup.service
    service.run_once()
    first = service.get_map()["regions"][0]
    service.run_once()
    assert service.get_map()["regions"][0]["metadata"]["scene_revision"] == first["metadata"]["scene_revision"]

def test_multiview_conflict_prevents_automatic_adoption(setup):
    from services.memory.semantic_map.scene_mapping import _consistent_visual_votes
    _service = setup.service
    result = SceneDecisionResult(category_scores={key: .95 if key == "office" else .01 for key in CATEGORIES},
        score_kind="nli_entailment", model_id="test", raw={"views": [
            {"nli": {key: {"probabilities": {"entailment": .95 if key == winner else .01}}
                     for key in CATEGORIES}} for winner in ("office", "meeting_room")]})
    assert _consistent_visual_votes(result, ["view1", "view2"], "office") is False

def test_missing_jev_key_preserves_readable_status_and_no_worker(setup):
    memory, backend, service = setup.memory, setup.backend, setup.service
    service.config = SceneMappingConfig(enabled=True, backend="jev_api", base_url="https://api.typesafe.ai/v1", model="jev-1.13.0")
    service._backend = None
    with pytest.raises(GatewayError) as unavailable:
        service.start()
    assert unavailable.value.error_code == "scene_decision_credentials_missing"
    status = service.status()
    assert not status["running"] and status["last_error"]["code"] == "scene_decision_credentials_missing"
    assert "api_key" not in status

def test_enabling_adoption_reprocesses_cached_candidate_and_persists_visible_name(setup):
    memory, backend, service = setup.memory, setup.backend, setup.service
    for x in (2, 3):
        remember(setup, x)
    first = service.run_once(background=True)
    assert first['processed_ids'] and not first['applied_ids']
    row = service.get_map()['regions'][0]
    assert row['metadata']['last_decision']['adoption_blockers'] == ['automatic_adoption_disabled']
    service.run_once(background=True)
    service.config = replace(service.config, auto_apply=True)
    adopted = service.run_once(background=True)
    assert adopted['applied_ids']
    row = service.get_map()['regions'][0]
    assert row['primary_label'] == '办公室'
    assert row['metadata']['label_source'] == 'model'
    assert row['review_status'] == 'auto_labeled'
    assert any(node['name'] == '办公室' for node in service.graph.query()['nodes'])
    assert service.get_map()['regions'][0]['primary_label'] == '办公室'
    service.run_once(background=True)

def test_changed_adoption_threshold_rechecks_candidate_without_relaxing_evidence(setup):
    memory, backend, service = setup.memory, setup.backend, setup.service
    for x in (2, 3):remember(setup, x)
    service.config = replace(service.config, auto_apply=True, min_label_score=.99)
    result = service.run_once(background=True)
    assert not result['applied_ids']
    assert 'label_score_below_threshold' in service.get_map()['regions'][0]['metadata']['last_decision']['adoption_blockers']
    service.config = replace(service.config, min_label_score=.9)
    assert service.run_once(background=True)['applied_ids']

def test_adopted_label_survives_new_single_view_and_cold_restore(setup, monkeypatch):
    from datetime import timedelta
    import services.memory.semantic_map.scene_mapping as mapping_module

    memory, backend, service = setup.memory, setup.backend, setup.service
    start = utc_now()
    monkeypatch.setattr(mapping_module.clock, 'source_now_ns', lambda: round(start.timestamp() * 1e9))
    backend.winner = 'kitchen'
    for x in (2, 3):
        remember(setup, x, timestamp=start)
    assert service.run_once(apply_labels=True)['applied_ids']
    accepted = memory.records('scene_space')[0]
    before_revision = service.get_map()['regions'][0]['metadata']['scene_revision']

    later = start + timedelta(seconds=service.config.max_evidence_age_sec + 2)
    monkeypatch.setattr(mapping_module.clock, 'source_now_ns', lambda: round(later.timestamp() * 1e9))
    remember(setup, 2.2, timestamp=later)
    backend.winner = 'bedroom'
    result = service.run_once(apply_labels=True)
    assert result['processed_ids'] and not result['applied_ids']
    row = service.get_map()['regions'][0]
    assert row['primary_label'] == accepted.primary_label
    assert row['review_status'] == 'auto_labeled'
    assert row['metadata']['label_source'] == 'model'
    assert row['metadata']['category'] == 'kitchen'
    assert row['metadata']['scene_revision'] > before_revision
    assert row['metadata']['last_decision']['independent_view_count'] == 1
    assert row['metadata']['last_decision']['adopted'] is False
    assert 'independent_views_insufficient' in row['metadata']['last_decision']['adoption_blockers']
    assert row['candidate_labels'][0]['normalized_label'] == 'bedroom'
    evidence = row['metadata']['adopted_label_evidence']
    assert evidence['decision']['adopted'] is True
    assert evidence['decision']['independent_view_count'] == 2
    assert len(evidence['observation_samples']) == 2
    assert cold_map(setup)['regions'][0]['metadata']['adopted_label_evidence'] == evidence
    assert any(node['name'] == accepted.primary_label for node in service.graph.query()['nodes'])

    # 足够的新独立视角仍可修正旧自动名称，无新增分数比较门禁。
    remember(setup, 3.3, timestamp=later)
    assert service.run_once(apply_labels=True)['applied_ids']
    new = service.get_map()['regions'][0]
    assert new['primary_label'] == '卧室'
    assert new['metadata']['adopted_label_evidence']['category'] == 'bedroom'
    assert len(new['metadata']['adopted_label_evidence']['observation_samples']) == 2




def test_cold_resegmentation_ignores_retired_matching_room(setup):
    from contracts.naming import build_scene_space_id
    from contracts.spatial_memory import SceneSpaceReviewStatus

    setup.backend.winner = "kitchen"
    for x in (2, 3):
        remember(setup, x)
    active_id, = setup.service.run_once(apply_labels=True)["applied_ids"]
    active, = setup.memory.records("scene_space")
    retired = active.model_copy(update={
        "scene_space_id": build_scene_space_id("geometry", timestamp=utc_now(), suffix="000000ab"),
        "review_status": SceneSpaceReviewStatus.STALE,
        "primary_label": None,
    })
    setup.memory.write(lambda store: store.put("scene_space", retired))
    setup.view.advance()
    memory = new_memory(setup.root, setup.view)
    service = SceneMappingService(memory_service=memory, geometry_state=setup.view,
        config=setup.service.config, backend=Backend())
    try:
        service.run_once(apply_labels=False)
        node, = service.graph.query(kinds=["region"])["nodes"]
        assert (node["node_id"], node["name"]) == (active_id, active.primary_label)
    finally:
        service.close()
        memory.close()


def test_cold_scene_graph_reads_saved_name_with_changed_free_cells(setup):
    for x in (2, 3):
        remember(setup, x)
    accepted, = setup.service.run_once(apply_labels=True)["applied_ids"]
    saved, = setup.memory.records("scene_space")
    setup.view.cells[8, 8] = 100
    setup.view.advance()

    memory = new_memory(setup.root, setup.view)
    service = SceneMappingService(memory_service=memory, geometry_state=setup.view,
        config=setup.service.config, backend=Backend())
    try:
        node, = service.graph.query(kinds=["region"])["nodes"]
        assert (node["node_id"], node["name"]) == (accepted, saved.primary_label)
        assert list(memory.records("scene_space")) == [saved]
    finally:
        service.close()
        memory.close()

def test_cold_restore_keeps_room_when_same_grid_is_republished(setup):
    for x in (2, 3):
        remember(setup, x)
    accepted, = setup.service.run_once(apply_labels=True)["applied_ids"]
    setup.view.advance()

    memory = new_memory(setup.root, setup.view)
    service = SceneMappingService(memory_service=memory, geometry_state=setup.view,
        config=setup.service.config, backend=Backend())
    try:
        row, = service.get_map()["regions"]
        assert row["scene_space_id"] == accepted and row["review_status"] == "auto_labeled"
        node, = service.graph.query(kinds=["region"])["nodes"]
        assert node["node_id"] == accepted and node["name"] == "办公室"
    finally:
        service.close()
        memory.close()

def test_adopted_room_keeps_name_on_cold_resegmentation(setup, monkeypatch):
    import services.memory.semantic_map.scene_mapping as mapping_module

    start = utc_now()
    monkeypatch.setattr(mapping_module.clock, "source_now_ns", lambda: round(start.timestamp() * 1e9))
    setup.backend.winner = "bedroom"
    for x in (2, 3):
        remember(setup, x, timestamp=start)
    accepted, = setup.service.run_once(apply_labels=True)["applied_ids"]
    before, = setup.service.get_map()["regions"]

    # 冷加载后自由格边沿略有差别，房间仍继承同一编号，旧照片已超过决策时效。
    setup.view.cells[5:8, 5:13] = 100
    setup.view.advance()
    now = start + timedelta(seconds=setup.service.config.max_evidence_age_sec + 1)
    monkeypatch.setattr(mapping_module.clock, "source_now_ns", lambda: round(now.timestamp() * 1e9))
    memory = new_memory(setup.root, setup.view)
    service = SceneMappingService(memory_service=memory, geometry_state=setup.view,
        config=setup.service.config, backend=Backend())
    try:
        result = service.run_once(apply_labels=False)
        assert result["skipped"][0]["reason"] == "no_valid_observation_evidence"
        row, = service.get_map()["regions"]
        assert row["scene_space_id"] == accepted
        assert row["primary_label"] == "卧室" and row["review_status"] == "auto_labeled"
        assert row["metadata"]["adopted_label_evidence"] == before["metadata"]["adopted_label_evidence"]
        assert [node["name"] for node in service.graph.query(kinds=["region"])["nodes"]] == ["卧室"]
    finally:
        service.close()
        memory.close()


@pytest.mark.parametrize('weak_reason', ['low_score', 'adoption_disabled', 'unknown'])
def test_adopted_label_is_not_revoked_by_nonadopting_decision(setup, weak_reason):
    memory, backend, service = setup.memory, setup.backend, setup.service
    for x in (2, 3):
        remember(setup, x)
    service.run_once(apply_labels=True)
    if weak_reason == 'low_score':
        service.config = replace(service.config, min_label_score=.99)
    elif weak_reason == 'unknown':
        backend.winner = 'unknown'
    result = service.run_once(apply_labels=weak_reason != 'adoption_disabled')
    row = service.get_map()['regions'][0]
    assert result['processed_ids'] and not result['applied_ids']
    assert row['primary_label'] == '办公室' and row['review_status'] == 'auto_labeled'
    assert row['metadata']['last_decision']['adoption_blockers']
    assert row['metadata']['adopted_label_evidence']['decision']['category_scores']['office'] == .95

def test_regions_stay_readable_when_live_grid_revision_changes(setup):
    for x in (2, 3):
        remember(setup, x)
    assert setup.service.run_once(apply_labels=True)['applied_ids']
    region = setup.memory.records('scene_space')[0]
    # 定位状态下实时栅格时间戳持续变化，轮廓不变时区域仍然有效。
    setup.view.advance()
    assert [space.scene_space_id for space in setup.service.current_spaces()] == [region.scene_space_id]
    row = setup.service.get_map()['regions'][0]
    assert row['review_status'] == 'auto_labeled' and row['primary_label'] == '办公室'
    context = setup.memory.get_navigation_semantic_context()
    assert region.scene_space_id in {space.scene_space_id for space in context.scene_spaces}
    assert [node['name'] for node in setup.service.graph.query()['nodes'] if node['kind'] == 'region'] == ['办公室']

def test_changed_contour_with_inherited_id_keeps_name(setup):
    for x in (2, 3):
        remember(setup, x)
    assert setup.service.run_once(apply_labels=True)['applied_ids']
    before = setup.memory.records('scene_space')[0]
    setup.view.cells[5:15, 5:15] = 100
    setup.view.advance()
    _, spaces = setup.service._refresh_regions(lambda: None)
    after = spaces[0]
    assert after.scene_space_id == before.scene_space_id
    assert after.primary_label == '办公室' and after.review_status == before.review_status
    assert after.metadata['adopted_label_evidence'] == before.metadata['adopted_label_evidence']
    # 轮廓变化只清除决策输入和观察样本，等新照片到来时复核。
    assert 'decision_inputs' not in after.metadata and 'last_decision' not in after.metadata
    assert not after.observation_samples and not after.candidate_labels

def test_no_evidence_does_not_adopt_and_category_catalog_refreshes_decision(setup,monkeypatch):
    result=setup.service.run_once(apply_labels=True)
    assert not result['applied_ids'] and result['skipped'][0]['reason']=='no_valid_observation_evidence'
    assert result['counts'] == {'named':0, 'candidate':0, 'skipped':1, 'failed':0}
    assert '跳过1（缺少有效观察证据 1）' in result['summary']
    remember(setup)
    setup.service.run_once(background=True)
    unchanged=setup.service.run_once(background=True)
    assert unchanged['skipped'][0]['reason']=='evidence_unchanged'
    monkeypatch.setitem(CATEGORIES,'living_room','客厅：休闲与会客区域，需实际图像证据。')
    assert setup.service.run_once(background=True)['processed_ids']


def test_label_sql_failure_rolls_back_record_and_next_write_can_succeed(setup,monkeypatch):
    from services.memory.store import MemoryStore
    setup.service.run_once()
    before=setup.memory.records('scene_space')[0]
    put=MemoryStore.put
    def broken(store,kind,record):
        result=put(store,kind,record)
        if kind=='scene_space':raise RuntimeError('injected failure after SQL before transaction completion')
        return result
    with monkeypatch.context() as patched:
        patched.setattr(MemoryStore,'put',broken)
        with pytest.raises(RuntimeError,match='injected failure'):
            setup.service.update_label(scene_space_id=before.scene_space_id,map_name='实验室',
                expected_revision=before.metadata['scene_revision'],label='不能留下',requested_by='test')
    assert setup.memory.records('scene_space')[0]==before
    saved=setup.service.update_label(scene_space_id=before.scene_space_id,map_name='实验室',
        expected_revision=before.metadata['scene_revision'],label='事务后可写',requested_by='test')
    assert saved.primary_label=='事务后可写'


def test_empty_map_response_keeps_all_public_fields(setup):
    setup.view.cells[:]=100
    setup.service.run_once()
    result=setup.service.get_map()
    assert result['regions']==[] and result['region_count']==0
    assert result['map_binding']['map_name']=='实验室'
    assert result['navigation_checked'] is False


def test_committed_region_updates_publish_detached_full_json(setup):
    setup.service.run_once()
    before=setup.service.get_map();row=before['regions'][0]
    frames=[]
    setup.service.stream_bus=SimpleNamespace(publish=lambda topic,**kw:frames.append((topic,kw['payload'])))
    for i in range(4):
        setup.service.update_label(scene_space_id=row['scene_space_id'],map_name='实验室',
            expected_revision=row['metadata']['scene_revision']+i,label='区域%d'%i,requested_by='test')
        assert frames[-1][0]=='memory.scene_spaces'
        assert frames[-1][1]==setup.service.get_map()
    assert [frame[1]['regions'][0]['primary_label'] for frame in frames]==['区域%d'%i for i in range(4)]
    assert before['regions'][0]['primary_label'] is None


def cold_map(setup):
    memory=new_memory(setup.root,setup.view)
    service=SceneMappingService(memory_service=memory,geometry_state=setup.view,
        config=SceneMappingConfig(enabled=False),backend=Backend())
    try:return service.get_map()
    finally:service.close();memory.close()


@pytest.mark.parametrize('outcome',['complete','cancel','stop','map_change'])
def test_explicit_refresh_waits_for_busy_worker_and_obeys_task_scope(setup,outcome):
    from concurrent.futures import ThreadPoolExecutor
    from core.tasks import Cancelled
    remember(setup)
    capture=setup.service.memory.capture_scene_mapping_state()
    entered,release,waiting,cancelled=(threading.Event() for _ in range(4))
    def held():entered.set();assert release.wait(3)
    def check():
        waiting.set()
        if cancelled.is_set():raise Cancelled('等待中的语义刷新已取消')
    setup.backend.hook=held
    setup.service.start()
    with ThreadPoolExecutor(max_workers=1) as pool:
        try:
            assert entered.wait(2)
            pending=pool.submit(setup.service.run_once,cancel_check=check,expected_capture=capture)
            assert waiting.wait(1) and not pending.done()
            if outcome=='cancel':
                cancelled.set()
                with pytest.raises(Cancelled):pending.result(timeout=1)
            elif outcome=='stop':
                setup.service.stop(wait_sec=0)
                with pytest.raises(GatewayError) as error:pending.result(timeout=1)
                assert error.value.error_code=='scene_mapping_stopped'
            elif outcome=='map_change':
                setup.view.switch('changed-while-waiting');setup.memory.write(lambda store:None)
                release.set()
                with pytest.raises(GatewayError) as error:pending.result(timeout=2)
                assert error.value.error_code=='scene_scope_changed'
            else:
                release.set()
                assert pending.result(timeout=2)['completed']
        finally:
            cancelled.set();release.set();setup.service.stop(wait_sec=2)


def test_public_refresh_deadline_while_waiting_does_not_adopt_later(setup):
    from core.capability import CapabilityTable
    from core.event_bus import EventBus
    from core.tasks import TaskRunner,TaskState
    from gateways.invoke import invoke
    from gateways.capabilities.memory import CAPABILITIES
    remember(setup)
    entered,release=threading.Event(),threading.Event()
    setup.backend.hook=lambda:(entered.set(),release.wait(3))
    setup.service.start()
    events=EventBus()
    platform=SimpleNamespace(scene_mapping=setup.service,memory=setup.memory,events=events,
        ensure=lambda *_, **kwargs:None,capabilities=CapabilityTable(),robot=SimpleNamespace(manifest=SimpleNamespace(robot_name='test')))
    for cap in CAPABILITIES:platform.capabilities.register(cap)
    platform.tasks=TaskRunner(platform)
    try:
        assert entered.wait(2)
        task=invoke(platform,'refresh_semantic_map',{'timeout_sec':1,'apply_labels':True},'test')['task']
        end=time.monotonic()+2
        while time.monotonic()<end and platform.tasks.status(task['task_id']).state in (TaskState.RUNNING,TaskState.CANCELLING):
            threading.Event().wait(.01)
        assert platform.tasks.status(task['task_id']).state is TaskState.TIMED_OUT
        release.set();setup.service.stop(wait_sec=2)
        assert all(space.primary_label is None for space in setup.memory.records('scene_space'))
    finally:
        release.set();platform.tasks.shutdown();events.shutdown();setup.service.stop(wait_sec=2)


def test_agent_memory_overview_search_and_detail_share_region(setup):
    from gateways.capabilities.memory_queries import get_memory_item, search_memory

    entry = remember(setup, 2)
    setup.service.run_once(apply_labels=False)
    overview = setup.service.graph.overview(include_image=True)
    room, = overview["rooms"]
    assert overview["current_room"] == room["code"]
    assert len(overview["summary"]) <= 700
    assert overview["artifact"]["metadata"]["graph_revision"] == overview["graph_revision"]
    runtime = SimpleNamespace(memory=setup.memory, geometry_state=setup.view, scene_mapping=setup.service)
    result = search_memory(runtime, {"query": "电脑", "kind": "scene", "room": room["code"],
                                     "near": {"x": 2., "y": 2., "radius_m": .2}})
    assert [item["id"] for item in result["items"]] == [entry.memory_id]
    assert result["images"][0].artifact_id == entry.artifact_ids[0]
    assert not search_memory(runtime, {"query": "电脑", "near": {"x": 9., "y": 9., "radius_m": .2}})["items"]
    assert get_memory_item(runtime, {"id": entry.memory_id})["record"] == entry
    assert get_memory_item(runtime, {"id": room["id"]})["record"].scene_space_id == room["id"]


@pytest.mark.parametrize("cloud_version,has_position", [(7, True), (8, False), (None, False)])
def test_recall_persists_historical_evidence_and_uses_only_matching_cloud(setup, cloud_version, has_position):
    from contracts.geometry import Transform
    from contracts.image import CameraInfo
    from contracts.perception import BoundingBox2D, Detection2D
    from core.state_store import StateStore
    from services.perception.base import DetectionBundle, DetectorBackendSpec
    from services.perception.detectors import DetectorPipeline
    from services.perception.service import PerceptionService

    spec = DetectorBackendSpec("fixture", "yolo_world", metadata={
        "supports_dynamic_vocabulary": True, "dynamic_class_metadata_keys": ["target_classes"]})

    def detect(frame, camera):
        assert frame.metadata["target_classes"] == ["refrigerator"]
        return DetectionBundle((Detection2D(label="refrigerator", score=.9,
            bbox=BoundingBox2D(x_px=0, y_px=0, width_px=8, height_px=8)),),
            metadata={"class_prompt_applied": True})

    entry = remember(setup)
    photo = setup.memory.read_photo(entry.artifact_ids[0])
    camera = CameraInfo(camera_id="front", frame_id="camera", width_px=8, height_px=8, fx=8., fy=8., cx=4., cy=4.)
    edge = Transform(parent_frame_id="base_link", child_frame_id="camera")
    pose = entry.pose.model_copy(update={"session_id": 7, "source_timestamp_ns": 12345})
    metadata = dict(entry.metadata)
    if cloud_version is not None:
        metadata["keyframe_calibration"] = {"camera_info": camera.model_dump(mode="json"),
                                            "camera_transform": edge.model_dump(mode="json")}
    entry = entry.model_copy(update={"pose": pose, "metadata": metadata})
    setup.memory.write(lambda store: store.put("memory", entry))
    points = np.array([[2+(index-3)*.05, 2., 2.] for index in range(7)])

    def cloud(lower, upper):
        return points, cloud_version, 0

    service = PerceptionService(provider_owner=None, artifact_service=None, state_store=StateStore(),
        detector_pipeline=DetectorPipeline((SimpleNamespace(spec=spec, detect=detect),)),
        geometry_client=SimpleNamespace(get_dense_cloud_region=cloud))
    try:
        detected = service.detect_keyframe(photo, entry, "refrigerator", detector_backend_name="fixture")
        assert service.get_latest_perception() is None
        state = setup.view.snapshot()
        kwargs = {"query": "refrigerator", "state": state, "cancel_check": lambda: None}
        saved, = setup.memory.record_keyframe_recall(entry, detected, **kwargs)
        assert saved.source_memory_id == entry.memory_id and saved.artifact_ids == entry.artifact_ids
        assert saved.timestamp == pose.timestamp
        assert saved.metadata["observation_only"] is not has_position
        if has_position:
            assert saved.pose.position.z == pytest.approx(2.)
        else:
            assert saved.pose == pose
        assert setup.memory.record_keyframe_recall(entry, detected, **kwargs) == (saved,)
        assert setup.memory.records("observation") == (saved,)
        assert not setup.memory.records("instance")
    finally:
        service.close()


def test_empty_object_search_explains_explicit_recall_cost(setup):
    from gateways.capabilities.keyframes import KEYFRAME_RECALL
    from gateways.capabilities.memory_queries import search_memory

    runtime = SimpleNamespace(memory=setup.memory, geometry_state=setup.view, scene_mapping=setup.service)
    for kind in ({}, {"kind": "object"}, {"kind": "room"}):
        response = search_memory(runtime, {"query": "refrigerator", **kind})
        assert response["items"] == []
        if kind.get("kind") == "room":
            assert response["message"] == "当前记忆查询没有命中。"
        else:
            assert all(word in response["message"] for word in ("显式调用 recall_keyframes", "24 帧", "120 秒", "每帧运行"))
    assert all(word in KEYFRAME_RECALL.description for word in ("24 帧", "120 秒", "机器人端", "max_frames"))
    assert setup.memory.records("observation") == ()


def test_default_first_map_has_overview_and_navigable_region(tmp_path, platform_factory, geometry_service, monkeypatch):
    from fastapi import FastAPI
    from fastapi.testclient import TestClient
    from gateways.mcp.protocol import build_mcp_router
    from services.geometry.proto_gen import geometry_runtime_pb2 as pb
    from tests.conftest import isolated_platform_config

    def reject_model(_config):
        pytest.fail("默认区域分割不应构造模型后端")

    config = isolated_platform_config(tmp_path / "first-map")
    assert config.scene_mapping.enabled and not config.scene_mapping.auto_start
    assert config.scene_mapping.interval_sec == 10
    server = geometry_service.server
    config.geometry.external.port = int(server.target.rsplit(":", 1)[1])
    monkeypatch.setattr("gateways.platform.GeometryStateView", lambda *_: geometry_service.state)
    monkeypatch.setattr("gateways.platform.components.ensure", lambda *_: None)
    monkeypatch.setattr(SceneMappingService, "_build_backend", staticmethod(reject_model))
    platform = platform_factory(config=config, start=True)
    monkeypatch.setattr(platform.motion, "begin", lambda: 7)
    assert platform.scene_mapping.status()["partitioning"]

    def wait_until(predicate, timeout):
        deadline = time.monotonic() + timeout
        while not predicate():
            assert time.monotonic() < deadline, platform.scene_mapping.status()
            time.sleep(.01)

    with server.lock:
        server.state.phase = pb.SESSION_PHASE_MAPPING
        server.state.map_name = "首张地图"
        server.state.pose.CopyFrom(pb.Pose(frame_id="map", timestamp_ns=time.time_ns(),
            position=pb.Vec3(x=2., y=2.), orientation=pb.Quat(w=1.)))
    server.publish()
    wait_until(lambda: platform.memory.current_library == "首张地图" and bool(server.subscribers["map"]), 3)
    cells = np.full((60, 60), 100, dtype=np.int8)
    cells[5:55, 5:55] = 0
    data = cells.tobytes()
    server.publish_map(pb.MapUpdate(map_name="首张地图", data=data, raw_data=data,
        meta=pb.OccupancyGridMeta(width=60, height=60, resolution=.1, frame_id="map", timestamp_ns=time.time_ns())))
    wait_until(lambda: bool(platform.memory.records("scene_space")), config.scene_mapping.interval_sec + 3)

    app = FastAPI()
    app.include_router(build_mcp_router(platform))
    with TestClient(app) as client:
        def call(name, arguments):
            reply = client.post("/mcp", json={"jsonrpc": "2.0", "id": 1, "method": "tools/call",
                "params": {"name": name, "arguments": arguments}}).json()["result"]
            assert not reply["isError"], reply
            return reply["structuredContent"]

        overview = call("get_map_overview", {})
        room, = overview["rooms"]
        assert room["code"] == "R1" and room["area_m2"] == pytest.approx(25.)
        assert "R1" in overview["summary"]
        saved, = platform.memory.records("scene_space")
        assert saved.scene_space_id == room["id"] and not saved.primary_label
        assert platform.scene_mapping.status()["last_error"] is None
        task = call("call_extended_tool", {"name": "navigate_to_named_location",
            "arguments": {"target_name": room["id"], "timeout_sec": 5}})["task"]
        finished = call("wait_task", {"task_id": task["task_id"], "timeout_sec": 5})["task"]
        assert finished["state"] == "succeeded", finished
        assert finished["result"]["verification"] == {"verified": True, "method": "inside_region"}
        goal, = server.goals
        assert goal["map_name"] == "首张地图"


def test_partitioning_worker_can_start_model_naming(setup):
    service = setup.service
    remember(setup, 2)
    remember(setup, 3)
    service.config.interval_sec = .1
    try:
        assert service.start(name_regions=False)["partitioning"]
        deadline = time.monotonic() + 3
        while service.status()["cycles"] == 0:
            assert time.monotonic() < deadline, service.status()
            time.sleep(.01)
        assert setup.backend.last_request is None
        called = threading.Event()
        setup.backend.hook = called.set
        status = service.start()
        assert status["running"] and not status["partitioning"]
        assert called.wait(3)
    finally:
        service.stop()
