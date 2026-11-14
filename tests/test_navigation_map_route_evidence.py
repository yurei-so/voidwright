import unittest

from tools.navigation_map import route_physical_evidence


class NavigationMapRouteEvidenceTests(unittest.TestCase):
    def test_route_physical_claims_are_preserved(self):
        fields = {
            "plannerModel": "2d_occupancy_hypothesis",
            "physicalTraversability": "UNKNOWN",
            "fullRouteSweptClearance": "UNKNOWN",
            "fullRouteWheelSupport": "UNKNOWN",
        }
        self.assertEqual(route_physical_evidence(fields), fields)

    def test_legacy_route_without_physical_claims_stays_unknown(self):
        self.assertEqual(route_physical_evidence({}), {
            "plannerModel": "UNKNOWN",
            "physicalTraversability": "UNKNOWN",
            "fullRouteSweptClearance": "UNKNOWN",
            "fullRouteWheelSupport": "UNKNOWN",
        })


if __name__ == "__main__":
    unittest.main()
