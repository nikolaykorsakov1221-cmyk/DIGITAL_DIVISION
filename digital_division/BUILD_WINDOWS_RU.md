# Сборка на Windows

Рабочий вариант: native Windows, GNU Make, MinGW GCC для host-тестов и
Arm GNU Toolchain 13.3.Rel1 (GCC 13.3.1) для SPEDIXF405. WSL не требуется.

1. Инициализировать закреплённые подмодули:

   ```text
   git submodule update --init src/config lib/modules/mavlink lib/modules/dronecan/libcanard
   ```

2. Скопировать `digital_division/local-tools.example.json` в
   `digital_division/local-tools.json` и указать пути к установленным инструментам.
   Относительные пути считаются от корня репозитория. На исходном компьютере
   этот файл уже подготовлен и ссылается на ранее установленные инструменты.
   Локальный файл исключён из Git; компиляторы не включаются в репозиторий.

3. Из корня проекта проверить параметры:

   ```powershell
   powershell -NoProfile -ExecutionPolicy Bypass -File digital_division/build.ps1 -Board SPEDIXF405 -Action Plan
   ```

4. Запустить нужную операцию тем же способом, заменив `-Action Plan`:

   | Значение | Операция |
   |---|---|
   | `Checks` | Статические проверки |
   | `Test` | Все host-тесты |
   | `Build` | Сборка HEX для выбранной платы |

`-ExecutionPolicy Bypass` относится только к запускаемому процессу PowerShell;
команда не меняет системную политику. Журналы сборки находятся в
`build/digital_division/`, тестов — в `obj/test-windows-gcc/`.

Результат новой сборки: `obj/digital-division_2026.12.1_STM32F405_SPEDIXF405.hex`.
Это сборка текущего коммита `main`; исходная проверенная r4 сохранена отдельно
в `releases/SPEDIXF405/r4/`. Не заменять её новым файлом под тем же номером.

Скрипт использует существующую сборочную систему Betaflight. Перед переходом на
другую версию Betaflight следует проверить параметры версии и требования к SDK.
Для другого MCU могут потребоваться дополнительные платформенные подмодули.
`Plan` проверяет наличие инструментов и конфигурации; он не подтверждает сборку
или работоспособность новой платы.

