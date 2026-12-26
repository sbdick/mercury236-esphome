"""Подсказка по заводскому адресу. Работает локально, без обмена со счётчиком."""
import argparse
import re


def addresses(suffix, index_d=False):
    if not re.fullmatch(r"[0-9]{3}", suffix):
        raise ValueError("Введите ровно три последние цифры, например 007")
    value = int(suffix)
    if index_d:
        if value > 124:
            value %= 100
        while value < 17:
            value += 10
        return [value]
    if value == 240:
        return [40, 240]
    return [(value if value < 240 else value % 100) or 1]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("suffix", help="последние три цифры заводского номера")
    parser.add_argument("--d", action="store_true", help="индекс D в обозначении модели")
    args = parser.parse_args()
    try:
        result = addresses(args.suffix, args.d)
    except ValueError as exc:
        parser.error(str(exc))
    if len(result) > 1:
        print("Для 240 документы расходятся. Сверьте адрес с формуляром или конфигуратором.")
    for value in result:
        print(f"mercury_address: {value}  # 0x{value:02X}")
