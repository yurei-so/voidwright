#!/usr/bin/env python3
"""Evidence-bound, read-only recovery decision preview from saved W artifacts."""
import argparse
import hashlib
import json
from pathlib import Path


def read(path):
    raw = path.read_bytes()
    return json.loads(raw), hashlib.sha256(raw).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--fixture', type=Path, required=True)
    parser.add_argument('--recovery', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    fixture, fixture_hash = read(args.fixture)
    recovery, recovery_hash = read(args.recovery)
    if fixture.get('schema') != 'voidwright.offline-route-fixture.v1' or fixture.get('snapshotId') != recovery.get('snapshotId'):
        raise ValueError('saved fixture and recovery preview do not share a snapshot')
    limit = fixture.get('recoveryLimitMeters')
    if limit != 2.0:
        raise ValueError('unexpected W recovery limit')
    candidates = []
    for candidate in recovery.get('recoveryCandidates', []):
        distance = candidate['reverseDistanceM']
        candidates.append({
            'candidateId': candidate['candidateId'],
            'estimatedReverseMeters': distance,
            'authorizedRecoveryAllowanceMeters': limit,
            'withinDistanceCap': 0 <= distance <= limit,
            'predictedEndWorld': candidate['predictedEndWorld'],
            'rearClearance': candidate['rearClearance'],
            'groundSupport': candidate['groundSupport'],
            'steeringFeasibility': candidate['steeringFeasibility'],
            'forwardExit': candidate['forwardReplan'],
            'forwardFeasibility': 'UNKNOWN',
            'sensorEvidence': candidate['evidenceFreshness'],
            'controllerCompatibility': 'UNKNOWN_NO_RUN_BOUND_REVERSE_CAPABILITY',
            'budgetFeasibility': 'UNKNOWN_NO_VALIDATED_FORWARD_CONTINUATION',
            'status': 'REJECTED',
            'rejectedReason': candidate['reason'],
            'previousFailureHotspots': candidate['similarPreviousFailureHotspots'],
        })
    preview = {
        'schema': 'voidwright.forward-opportunity-recovery-preview.v1',
        'snapshotId': fixture['snapshotId'],
        'planId': fixture['planId'],
        'sources': {'fixtureSha256': fixture_hash, 'recoveryPreviewSha256': recovery_hash},
        'initialPose': {'plane': fixture['start'], 'headingRadians': fixture['headingRadians'],
                        'world': candidates and recovery['recoveryCandidates'][0]['startWorld']},
        'forwardBlockReason': 'UNVERIFIED',
        'forwardBlockExplanation': 'No complete fresh forward swept-clearance and ground-support certificate proves a physical dead end',
        'state': 'BLOCKED',
        'authorizedRecoveryAllowanceMeters': limit,
        'recoveryBudgetReset': 'NOT_PERMITTED_BY_THIS_PREVIEW',
        'candidateReverseManeuvers': candidates,
        'recommendedRecoveryStoppingPoint': None,
        'validatedForwardEscape': None,
        'requiresAdditionalAuthorization': 'UNKNOWN; preview grants none',
        'executionPermission': False,
    }
    args.output.write_text(json.dumps(preview, indent=2) + '\n')
    print(args.output)


if __name__ == '__main__':
    main()
