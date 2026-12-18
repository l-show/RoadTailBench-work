import csv
import json
from collections import Counter
from pathlib import Path


METADATA = Path(__file__).resolve().parents[2] / 'RoadTailBench' / 'metadata'


def test_all_scenario_labels_are_present_and_consistent():
    taxonomy = json.loads((METADATA / 'capability_taxonomy.json').read_text())
    hazard_names = {
        item['label_zh']: item['name']
        for item in taxonomy['hazard_type']['items']
    }
    paths = sorted(METADATA.glob('RTB*.json'))
    assert len(paths) == 108
    assert sum(not path.stem.endswith('E') for path in paths) == 100
    for path in paths:
        data = json.loads(path.read_text())
        labels = data['hazard_labels']
        actions = data['ego_actions']
        assert labels and actions, path.stem
        types = [hazard_names[label] for label in labels]
        for field, selected in [('hazard_type', types), ('ego_action', actions)]:
            vector = data['capability_vector'][field]
            assert set(selected) <= set(vector['names']), path.stem
            assert vector['values'] == [
                int(name in selected) for name in vector['names']
            ], path.stem
        for hazard in data['hazards']:
            assert hazard['type'] == types[0], path.stem
            assert hazard['types'] == types, path.stem
            assert hazard['labels'] == labels, path.stem


def test_author_supplied_labels_for_057_and_067():
    expected = {
        'RTB057': (
            ['照明设施', '视距不良'],
            ['Yielding', 'Crossing', 'Braking'],
        ),
        'RTB067': (
            ['道路交叉', '路面情况', '恶劣天气'],
            ['Braking', 'Yielding', 'Following', 'Crossing'],
        ),
    }
    for scene, (labels, actions) in expected.items():
        data = json.loads((METADATA / (scene + '.json')).read_text())
        assert data['hazard_labels'] == labels
        assert data['ego_actions'] == actions


def test_metadata_audits_and_summary_match_base_scene_labels():
    audit = json.loads((METADATA / 'metadata_audit.json').read_text())
    summary = json.loads((METADATA / 'metadata_summary.json').read_text())
    assert len(audit) == summary['scenario_count'] == 100
    assert [row['scenario_id'] for row in audit] == summary['scenario_ids']
    with (METADATA / 'metadata_audit.csv').open(newline='') as stream:
        csv_rows = list(csv.DictReader(stream))
    assert csv_rows == [
        {key: str(value) for key, value in row.items()} for row in audit
    ]
    for field, vector_field, count_field in [
        ('hazard_types', 'hazard_type', 'hazard_type_counts'),
        ('ego_actions', 'ego_action', 'ego_action_counts'),
    ]:
        counts = Counter()
        for row in audit:
            data = json.loads((METADATA / (row['scenario_id'] + '.json')).read_text())
            vector = data['capability_vector'][vector_field]
            selected = [
                name for name, value in zip(vector['names'], vector['values']) if value
            ]
            assert row[field] == '/'.join(selected), row['scenario_id']
            counts.update(selected)
        assert summary[count_field] == dict(counts)
