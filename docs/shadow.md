## Shadow Component

[![esp32_arduino](https://img.shields.io/badge/ESP32-Arduino-darkcyan.svg)](https://esphome.io/)
[![esp32_esp_idf](https://img.shields.io/badge/ESP--IDF-blue.svg)](https://esphome.io/)

Allows you to run heavy C++ code in a background FreeRTOS task and safely trigger ESPHome actions on the main loop.

### Configuration

!!! example annotate "Configuration"

    ``` { .yaml .copy .annotate }
    external_components:
      - source:
          type: git
          url: https://github.com
          ref: main
        components: [shadow]
        refresh: 60s

    script:
      - id: bg_notify
        parameters:
          val: int
        then:
          - logger.log:
              format: "Background result: %d"
              args: ["val"]

    shadow:
      id: bg_worker
      startup_delay: 5s
      interval: 1.5min
      return_type: int # (1)!
      lambda: |- # (2)!
        int sum = 0;
        for (int i = 0; i < 1000; i++) {
          if (stop_requested.load()) return std::nullopt; # (3)!
          sum += i;
        }
        return sum;
      then: # (4)!
        - script.execute:
            id: bg_notify
            val: !lambda 'return x;'
    ```

    1. Optional return type (`void` by default). When specified, `lambda` must return `std::optional<T>`, and the unwrapped value becomes available as `x` inside `then`.
    2. Runs inside a dedicated FreeRTOS task. Do **not** call ESPHome component methods (`publish_state`, `script.execute`, etc.) directly here.
    3. Cooperative cancellation token (`const std::atomic<bool> &`, optional to use). Check it inside long loops to exit cleanly on OTA updates.
    4. Runs safely on the main ESPHome `loop()` thread after `lambda` finishes.

### Configuration variables

- **id** (*Optional*, [ID](https://esphome.io/guides/configuration-types/#id)): Manual ID for the shadow component.
- **lambda** (**Required**, [lambda](https://esphome.io/automations/templates/#config-lambda)): C++ code executed in the background RTOS task. Optionally receives `const std::atomic<bool> &stop_requested` to check for cancellation (e.g. during OTA).
- **interval** (*Optional*, [Time](https://esphome.io/guides/configuration-types/#time)): Interval between task executions. Defaults to `60s`.
- **startup_delay** (*Optional*, [Time](https://esphome.io/guides/configuration-types/#time)): Delay before the first execution. Defaults to `0s`.
- **priority** (*Optional*, int): FreeRTOS task priority (`1` to `10`). Defaults to `1`.
- **stack_size** (*Optional*, int): FreeRTOS task stack size in bytes (`2048` to `65536`). Defaults to `8192`.
- **return_type** (*Optional*, string): C++ type returned via `std::optional<T>` from `lambda` to `then` (e.g. `int`, `float`, `bool`, `std::string`). Defaults to `void`. Can only be set when `then` is configured.
- **then** (*Optional*, [Action](https://esphome.io/automations/actions/)): Action sequence executed on the main loop after `lambda` completes.
