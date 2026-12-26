import unittest
from address import addresses


class AddressTest(unittest.TestCase):
    def test_examples(self):
        for suffix, expected in {"000": 1, "007": 7, "034": 34, "100": 100,
                                 "200": 200, "239": 239, "241": 41, "700": 1,
                                 "734": 34, "999": 99}.items():
            self.assertEqual(addresses(suffix), [expected])
        self.assertEqual(addresses("240"), [40, 240])

    def test_d(self):
        for suffix, expected in {"000": 20, "007": 17, "016": 26, "017": 17,
                                 "124": 124, "125": 25, "507": 17}.items():
            self.assertEqual(addresses(suffix, True), [expected])

    def test_invalid(self):
        for suffix in ("", "34", "0a1", "12345678"):
            with self.assertRaises(ValueError):
                addresses(suffix)


if __name__ == "__main__":
    unittest.main()
