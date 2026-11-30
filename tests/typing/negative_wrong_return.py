from senior_contracts.mapping import MapCatalogData, MapCreateBody


def catalog() -> MapCatalogData:
    return MapCreateBody(name="Map", expected_generation=0)  # expect: return-value
