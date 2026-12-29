# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Explicit nominal deep-grasp intervention for the demo_open box."""
import copy
import math

BASELINE_DEPTH_M=.03
DEEP_DEPTH_M=.07
PROFILE={'name':'deep_engagement_70mm','baseline_depth_m':BASELINE_DEPTH_M,
         'depth_m':DEEP_DEPTH_M,'nominal_tip_clearance_m':.03}


def deep_geometry(geometry):
    """Keep the original pregrasp, yaw, box, environment and robot unchanged.

    The known straight 90 mm finger extends to the TCP. For the 100 mm
    box, 70 mm insertion leaves 30 mm nominal tip/support clearance.
    MoveIt must freshly validate the longer descent and all loaded paths.
    """
    result=copy.deepcopy(geometry)
    boxes=result['boxes']
    matches=[b for b in boxes if b['name']=='target_box']
    supports=[b for b in boxes if b['name']=='counter']
    if len(matches)!=1 or len(supports)!=1:
        raise ValueError('Deep engagement requires the nominal target and counter')
    box,counter=matches[0],supports[0]
    if box['size']!=[.06,.06,.10]:
        raise ValueError('Deep engagement is restricted to the 60x60x100 mm box')
    center=box['position']; grasp=result['grasp']; pre=result['pregrasp']
    if len(center)!=3 or len(grasp)!=3 or len(pre)!=3 or not all(
        math.isfinite(x) for x in center+grasp+pre+counter['position']+counter['size']):
        raise ValueError('Invalid deep engagement geometry')
    top=center[2]+box['size'][2]/2
    support=counter['position'][2]+counter['size'][2]/2
    if (grasp[:2]!=center[:2] or pre[:2]!=grasp[:2] or
            not math.isclose(top-grasp[2],BASELINE_DEPTH_M,abs_tol=1e-8) or
            not math.isclose(center[2]-box['size'][2]/2,support,abs_tol=1e-6) or
            pre[2]<=top):
        raise ValueError('Expected original upright nominal grasp geometry')
    grasp[2]=top-DEEP_DEPTH_M
    if grasp[2]-support<.029999:
        raise ValueError('Insufficient nominal finger tip clearance')
    return result


def reference_geometry_matches(reference,current):
    """Only allow the exact deterministic depth change, not other scene changes."""
    if 'geometry' not in reference or 'geometry' not in current: return False
    if 'grasp_profile' not in current:
        return reference.get('geometry')==current.get('geometry')
    if current['grasp_profile']!=PROFILE or 'grasp_profile' in reference:
        return False
    try:
        return deep_geometry(reference['geometry'])==current.get('geometry')
    except (ValueError,TypeError,KeyError,IndexError):
        return False
