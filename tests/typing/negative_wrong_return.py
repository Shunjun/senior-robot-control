from senior_contracts.mapping import MapCatalogData, MapCreateBody
from senior_motion_control.runtime_reports import RuntimeReports


def catalog() -> MapCatalogData:
    return MapCreateBody(name="Map", expected_generation=0)  # expect: return-value


def wrong_report(reports: RuntimeReports) -> None:
    reports.publish(object())  # expect: arg-type
