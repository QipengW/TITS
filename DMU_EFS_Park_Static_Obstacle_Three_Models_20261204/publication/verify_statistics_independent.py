"""Independent standard-library reconciliation of actual statistical exports.

No imports from the collector, publication builder, numpy, pandas or scipy.
Does not run or modify a planner or raw experiment. Run after audited exports.
"""
from pathlib import Path
import argparse
import csv
import json
import math
import statistics
from collections import defaultdict

ROOT = Path(__file__).resolve().parent.parent
KEYS = ('Map', 'ID', 'Width_m', 'Replicate')


def read(path):
    with path.open(encoding='utf-8-sig', newline='') as stream:
        return list(csv.DictReader(stream))


def number(value):
    try:
        result = float(value)
        return result if math.isfinite(result) else None
    except (TypeError, ValueError):
        return None


def yes(value):
    return str(value).lower() in ('true', '1', '1.0')


def key(row):
    return (row['Map'], row['ID'], float(row['Width_m']), int(float(row['Replicate'])))


def equal(actual, expected, label):
    a, b = number(actual), number(expected)
    assert (a is None and b is None) or (
        a is not None and b is not None and math.isclose(a, b, rel_tol=2e-10, abs_tol=2e-12)
    ), (label, actual, expected)


def exact_binomial(x, n):
    # Two-sided exact test under probability 1/2, using integer arithmetic.
    if not n:
        return 1.0
    return min(1.0, 2 * sum(math.comb(n, k) for k in range(min(x, n-x)+1)) / 2**n)


def verify_holm(rows, family):
    finite = sorted((float(r['P']), i) for i, r in enumerate(rows) if number(r['P']) is not None)
    high = 0.0
    for rank, (p, index) in enumerate(finite):
        high = max(high, min(1.0, p * (family-rank)))
        equal(rows[index]['P_Holm'], high, ('Holm', index))
    for row in rows:
        if number(row['P']) is None:
            assert number(row['P_Holm']) is None


def verify(phase):
    expected = 189 if phase == 'pilot' else 900
    batch = ROOT / ('Stage2_' + phase.title())
    table = ROOT / 'tables' / phase
    matrix = read(ROOT / 'protocol' / ('Pilot_Matrix.csv' if phase == 'pilot' else 'Formal_Matrix.csv'))
    observed = read(batch / 'All_Results.csv')
    published = read(table / 'All_Observed_Results.csv')
    original = {key(r): r for r in observed}
    rows = {key(r): r for r in published}
    assert len(original) == len(rows) == len(observed) == len(published) == expected
    assert set(original) == set(rows) == {key(r) for r in matrix}
    groups = defaultdict(list)
    for k, row in rows.items():
        source = original[k]
        assert row['Origin'] == source['Origin'] == 'NEW_EXECUTION'
        assert yes(row['FullPassed']) == yes(source['FullPassed'])
        for metric in ('PlanningTime_s', 'Length_m', 'RMSLateral_m', 'PlanClearanceLB_m', 'TrackClearanceLB_m'):
            equal(row.get(metric), source.get(metric), (k, metric))
        if yes(row['FullPassed']):
            assert yes(row['PlanStageAccepted']) and yes(row['TrackPhysical015Certified'])
            assert float(row['PlanClearanceLB_m']) >= .17 - 1e-12
            assert float(row['TrackClearanceLB_m']) >= .15 - 1e-12
            assert yes(row['NativeBudgetOK']) and not yes(row['ProgramException'])
        groups[k[:3]].append(row)
    repetitions = 3 if phase == 'pilot' else 20
    assert all(len(g) == repetitions for g in groups.values())
    summary = read(table / 'Full_Metric_Summary.csv')
    assert len(summary) == len(groups)
    stats_checked = 0
    for item in summary:
        g = groups[(item['Map'], item['ID'], float(item['Width_m']))]
        assert int(item['Executed']) == len(g)
        assert int(item['Passed']) == sum(yes(r['FullPassed']) for r in g)
        assert int(item['Failed']) == sum(not yes(r['FullPassed']) for r in g)
        for field in item:
            if not field.endswith('_Mean'):
                continue
            metric = field[:-5]
            eligible = g
            if metric in ('Length_m', 'GearSwitches', 'StationarySteeringSegments', 'PlanMaxStoredCurvature', 'PlanMaxMovingCurvatureRate'):
                eligible = [r for r in g if yes(r['PlanStageAccepted'])]
            elif metric == 'Duration_s':
                eligible = [r for r in g if yes(r['TimePassed'])]
            values = [v for r in eligible if (v := number(r.get(metric))) is not None]
            assert int(item[metric+'_N']) == len(values), (metric, item)
            truth = {'Mean': statistics.mean(values) if values else None,
                     'SD': statistics.stdev(values) if len(values) > 1 else None,
                     'Median': statistics.median(values) if values else None,
                     'Min': min(values) if values else None,
                     'Max': max(values) if values else None}
            for suffix, value in truth.items():
                equal(item[metric+'_'+suffix], value, (item['Map'], item['ID'], metric, suffix))
                stats_checked += 1
    primary = read(table / 'Paired_Success_Effects_Tests.csv')
    secondary = read(table / 'Paired_Continuous_Effects_Tests.csv')
    assert len(primary) == 30 and len(secondary) == 210
    for test in primary + secondary:
        selected = [(rows[(test['Map'], 'B00', float(test['Width_m']), rep)],
                     rows[(test['Map'], test['Comparator'], float(test['Width_m']), rep)])
                    for rep in range(1, repetitions+1)
                    if (test['Map'], 'B00', float(test['Width_m']), rep) in rows]
        if 'Metric' not in test:
            x = sum(yes(a['FullPassed']) and not yes(b['FullPassed']) for a, b in selected)
            y = sum(not yes(a['FullPassed']) and yes(b['FullPassed']) for a, b in selected)
            equal(test['N'], len(selected), 'binary N')
            equal(test['B00OnlySuccess'], x, 'binary x')
            equal(test['ComparatorOnlySuccess'], y, 'binary y')
            equal(test['P'], exact_binomial(x, x+y) if selected else None, 'McNemar p')
            equal(test['PairedSuccessRiskDifference'], (x-y)/len(selected) if selected else None, 'risk difference')
        else:
            metric = test['Metric']
            pairs = selected if metric == 'PlanningTime_s' else [(a,b) for a,b in selected if yes(a['FullPassed']) and yes(b['FullPassed'])]
            differences = [float(a[metric])-float(b[metric]) for a,b in pairs if number(a.get(metric)) is not None and number(b.get(metric)) is not None]
            nonzero = [v for v in differences if v != 0]
            equal(test['N'], len(differences), 'continuous N')
            equal(test['NonzeroPairs'], len(nonzero), 'sign N')
            equal(test['P'], exact_binomial(sum(v>0 for v in nonzero), len(nonzero)) if differences else None, 'exact sign p')
            equal(test['MeanDifference'], statistics.mean(differences) if differences else None, 'mean difference')
            equal(test['SampleSD'], statistics.stdev(differences) if len(differences)>1 else None, 'difference sample SD')
    verify_holm(primary, 90)
    verify_holm(secondary, 630)
    maptests = read(table / 'Map_Paired_Comparisons.csv')
    assert len(maptests) == 288
    for test in maptests:
        selected = [(rows[(test['Map'], test['ID'], float(test['Width_m']), rep)],
                     rows[('S0', test['ID'], float(test['Width_m']), rep)])
                    for rep in range(1, repetitions+1)
                    if (test['Map'], test['ID'], float(test['Width_m']), rep) in rows]
        if test['Metric'] == 'CompleteProcess':
            x = sum(yes(a['FullPassed']) and not yes(b['FullPassed']) for a,b in selected)
            y = sum(not yes(a['FullPassed']) and yes(b['FullPassed']) for a,b in selected)
            equal(test['N'], len(selected), 'map binary N')
            equal(test['P'], exact_binomial(x, x+y) if selected else None, 'map McNemar p')
            equal(test['Effect'], (x-y)/len(selected) if selected else None, 'map risk difference')
        else:
            metric = test['Metric']
            pairs = selected if metric == 'PlanningTime_s' else [(a,b) for a,b in selected if yes(a['FullPassed']) and yes(b['FullPassed'])]
            differences = [float(a[metric])-float(b[metric]) for a,b in pairs if number(a.get(metric)) is not None and number(b.get(metric)) is not None]
            nonzero = [v for v in differences if v != 0]
            equal(test['N'], len(differences), 'map continuous N')
            equal(test['NonzeroPairs'], len(nonzero), 'map sign N')
            equal(test['P'], exact_binomial(sum(v>0 for v in nonzero), len(nonzero)) if differences else None, 'map exact sign p')
            equal(test['MeanDifference'], statistics.mean(differences) if differences else None, 'map mean difference')
            equal(test['Effect'], test['MeanDifference'], 'map effect')
    verify_holm([r for r in maptests if r['Metric']=='CompleteProcess'], 84)
    verify_holm([r for r in maptests if r['Metric']!='CompleteProcess'], 588)
    report = dict(Passed=True, Phase=phase, ActualRecords=expected,
                  CompleteProcessPassed=sum(yes(r['FullPassed']) for r in observed),
                  ConfigurationGroups=len(groups), SummaryValuesIndependentlyChecked=stats_checked,
                  ExactBinaryContrasts=30, ExactContinuousContrasts=210,
                  MapBinaryContrasts=36, MapContinuousContrasts=252,
                  PrimaryAndSecondaryHolmVerified=True,
                  RawDataModified=False, PlannerCalls=0,
                  Scope='Counts, stage eligibility, means, sample SD, medians, ranges, exact McNemar/sign tests and Holm. Does not repeat continuous geometry certification or visual review.')
    (table / 'Independent_Statistics_QA.json').write_text(json.dumps(report, indent=2), encoding='utf8')
    print(json.dumps(report))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('phase', choices=['pilot', 'formal'])
    verify(parser.parse_args().phase)
