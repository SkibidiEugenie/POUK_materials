**Автомат «Миссия (срок и исход)»** (`M`), начальное состояние `IDLE`

| Состояние | Расшифровка | Маркировано |
|---|---|---|
| `IDLE` | ожидание команды пуска | нет |
| `RUN` | миссия идёт, срок не истёк | нет |
| `LATE` | срок 180 с истёк | нет |
| `DONE` | исход MISSION_DONE | да |
| `FAIL` | исход MISSION_FAILED | да |

| Из состояния | Событие | В состояние | Комментарий (физическая связь) |
|---|---|---|---|
| `IDLE` | `start` | `RUN` |  |
| `RUN` | `deadline` | `LATE` |  |
| `RUN` | `mission_done` | `DONE` |  |
| `RUN` | `mission_failed` | `FAIL` |  |
| `LATE` | `mission_failed` | `FAIL` |  |

**Автомат «Канал разрешения»** (`C`), начальное состояние `OK`

| Состояние | Расшифровка | Маркировано |
|---|---|---|
| `OK` | сигнал разрешения есть | да |
| `LOST` | сигнал пропал | да |

| Из состояния | Событие | В состояние | Комментарий (физическая связь) |
|---|---|---|---|
| `OK` | `estop_lost` | `LOST` |  |
| `LOST` | `estop_restored` | `OK` |  |

**Автомат «Платформа»** (`P`), начальное состояние `AT_START`

| Состояние | Расшифровка | Маркировано |
|---|---|---|
| `AT_START` | на стартовой площадке, стоит | да |
| `MOVING_TO_PICK` | едет к позиции захвата (DriveTo, T2–T3) | нет |
| `STOPPED_TO_PICK` | остановлена на пути к захвату (по команде или по потере разрешения) | да |
| `AT_PICK` | стоит в AT_PICK_POSE | да |
| `MOVING_TO_UNLOAD` | едет к зоне разгрузки (T6) | нет |
| `STOPPED_TO_UNLOAD` | остановлена на пути к разгрузке | да |
| `AT_UNLOAD` | стоит в AT_UNLOAD_POSE | да |

| Из состояния | Событие | В состояние | Комментарий (физическая связь) |
|---|---|---|---|
| `AT_START` | `c_go_pick` | `MOVING_TO_PICK` |  |
| `STOPPED_TO_PICK` | `c_go_pick` | `MOVING_TO_PICK` | повторный пуск после остановки |
| `MOVING_TO_PICK` | `at_pick` | `AT_PICK` |  |
| `MOVING_TO_PICK` | `c_stop` | `STOPPED_TO_PICK` |  |
| `MOVING_TO_PICK` | `estop_lost` | `STOPPED_TO_PICK` | приводы останавливаются по потере сигнала (2.2) |
| `AT_PICK` | `c_go_unload` | `MOVING_TO_UNLOAD` |  |
| `STOPPED_TO_UNLOAD` | `c_go_unload` | `MOVING_TO_UNLOAD` | повторный пуск после остановки |
| `MOVING_TO_UNLOAD` | `at_unload` | `AT_UNLOAD` |  |
| `MOVING_TO_UNLOAD` | `c_stop` | `STOPPED_TO_UNLOAD` |  |
| `MOVING_TO_UNLOAD` | `estop_lost` | `STOPPED_TO_UNLOAD` | приводы останавливаются по потере сигнала (2.2) |
| `MOVING_TO_PICK` | `collision` | `STOPPED_TO_PICK` | контакт останавливает платформу; возможен только при слепом ультразвуке (связь с «Восприятие») |
| `MOVING_TO_UNLOAD` | `collision` | `STOPPED_TO_UNLOAD` | то же |
| `AT_START`, `STOPPED_TO_PICK`, `AT_PICK`, `STOPPED_TO_UNLOAD`, `AT_UNLOAD` | `estop_lost` | то же (петля) | стоящая платформа остаётся стоять; событие нужно для синхронизации с каналом и рукой |
| `AT_PICK` | `c_arm_to_pre` | то же (петля) | рука идёт к стеллажу, только если платформа у стеллажа (досягаемость) |
| `AT_PICK` | `c_arm_approach` | то же (петля) | то же |
| `AT_UNLOAD` | `c_arm_to_place` | то же (петля) | рука идёт к столу, только если платформа у стола |
| `AT_PICK` | `grasp_ok` | то же (петля) | взять можно только у стеллажа |
| `AT_UNLOAD` | `placed` | то же (петля) | поставить на стол можно только у стола |
| `AT_UNLOAD` | `placed_bad` | то же (петля) | то же |
| `AT_UNLOAD` | `regrasp_ok` | то же (петля) | повторно взять изделие со стола можно только у стола |

**Автомат «Манипулятор»** (`A`), начальное состояние `Q0`

| Состояние | Расшифровка | Маркировано |
|---|---|---|
| `Q0` | поза переноса q_carry (с грузом или без) | да |
| `MOV_PRE` | движется в позу захода (0,10 м до изделия) | нет |
| `PRE` | в позе захода | нет |
| `MOV_APPR` | движется на последние 0,10 м к изделию (≤ 0,10 м/с, 2.6) | нет |
| `GRASP` | инструмент у изделия | нет |
| `MOV_CARRY` | возвращается в позу переноса (подъём 0,03 м, отвод, возврат) | нет |
| `MOV_PLACE` | движется к позе выгрузки над столом | нет |
| `PLACE` | в позе выгрузки | нет |
| `STOPPED` | остановлена по потере разрешения (ARM_HOLD) | нет |
| `FAULT` | отказ руки: датчик звена или ik_num | нет |

| Из состояния | Событие | В состояние | Комментарий (физическая связь) |
|---|---|---|---|
| `Q0` | `c_arm_to_pre` | `MOV_PRE` |  |
| `MOV_PRE` | `pre_done` | `PRE` |  |
| `PRE` | `c_arm_approach` | `MOV_APPR` |  |
| `MOV_APPR` | `appr_done` | `GRASP` |  |
| `PRE` | `c_arm_carry` | `MOV_CARRY` |  |
| `GRASP` | `c_arm_carry` | `MOV_CARRY` |  |
| `PLACE` | `c_arm_carry` | `MOV_CARRY` |  |
| `STOPPED` | `c_arm_carry` | `MOV_CARRY` |  |
| `FAULT` | `c_arm_carry` | `MOV_CARRY` | исход отказа: повторная команда возврата в позу переноса; при повторном отказе снова FAULT |
| `GRASP` | `c_arm_to_pre` | `MOV_PRE` | отвод на заход (0,10 м) при промахе: recovery GraspItem (2.4) |
| `MOV_CARRY` | `carry_done` | `Q0` |  |
| `Q0` | `c_arm_to_place` | `MOV_PLACE` |  |
| `MOV_PLACE` | `place_done` | `PLACE` |  |
| `MOV_PRE` | `estop_lost` | `STOPPED` | рука останавливается (setVelocity(0)) |
| `MOV_PRE` | `arm_fault` | `FAULT` |  |
| `MOV_APPR` | `estop_lost` | `STOPPED` | рука останавливается (setVelocity(0)) |
| `MOV_APPR` | `arm_fault` | `FAULT` |  |
| `MOV_CARRY` | `estop_lost` | `STOPPED` | рука останавливается (setVelocity(0)) |
| `MOV_CARRY` | `arm_fault` | `FAULT` |  |
| `MOV_PLACE` | `estop_lost` | `STOPPED` | рука останавливается (setVelocity(0)) |
| `MOV_PLACE` | `arm_fault` | `FAULT` |  |
| `Q0`, `PRE`, `GRASP`, `PLACE`, `STOPPED`, `FAULT` | `estop_lost` | то же (петля) | неподвижная рука остаётся на месте |
| `GRASP` | `grasp_ok` | то же (петля) | взять можно только инструментом у изделия |
| `PLACE` | `placed` | то же (петля) | поставить можно только из позы выгрузки |
| `PLACE` | `placed_bad` | то же (петля) | то же |
| `PLACE` | `regrasp_ok` | то же (петля) | повторно взять изделие со стола можно только из позы выгрузки (recovery UnloadToTable, 2.4) |
| `Q0`, `MOV_PRE`, `PRE`, `MOV_APPR`, `GRASP`, `MOV_CARRY`, `MOV_PLACE`, `STOPPED`, `FAULT` | `dropped_on_release` | то же (петля) | изделие падает, если пальцы раскрылись не в позе выгрузки |

**Автомат «Захват»** (`G`), начальное состояние `OPEN`

| Состояние | Расшифровка | Маркировано |
|---|---|---|
| `OPEN` | пальцы открыты (0,025 м каждый) | да |
| `CLOSING` | пальцы смыкаются | нет |
| `HOLDING` | пальцы остановились на изделии (0,020 м) | да |
| `CLOSED_EMPTY` | пальцы сомкнуты без изделия (промах) | нет |
| `OPENING` | пальцы раскрываются без изделия | нет |
| `RELEASING` | пальцы раскрываются, изделие отпускается | нет |

| Из состояния | Событие | В состояние | Комментарий (физическая связь) |
|---|---|---|---|
| `OPEN` | `c_close` | `CLOSING` |  |
| `CLOSING` | `grasp_ok` | `HOLDING` |  |
| `CLOSING` | `regrasp_ok` | `HOLDING` | повторный захват со стола |
| `CLOSING` | `grasp_miss` | `CLOSED_EMPTY` |  |
| `HOLDING` | `c_open` | `RELEASING` |  |
| `CLOSED_EMPTY` | `c_open` | `OPENING` |  |
| `OPENING` | `opened` | `OPEN` |  |
| `RELEASING` | `placed` | `OPEN` | отпускание в позе выгрузки у стола |
| `RELEASING` | `placed_bad` | `OPEN` | изделие поставлено, но вне области или лежит |
| `RELEASING` | `dropped_on_release` | `OPEN` | отпускание вне позы выгрузки |
| `HOLDING` | `item_lost` | `CLOSED_EMPTY` | изделие выскользнуло |

**Автомат «Восприятие»** (`V`), начальное состояние `CAM_OK/US_CLEAR`

| Состояние | Расшифровка | Маркировано |
|---|---|---|
| `CAM_OK/US_CLEAR` | камера отдаёт кадры; ультразвук исправен, препятствий нет | да |
| `CAM_OK/US_OBSTACLE` | камера отдаёт кадры; ультразвук видит препятствие ближе d_stop | да |
| `CAM_OK/US_LOST` | камера отдаёт кадры; ультразвук пропал (обнаружено за 416 мс) | да |
| `CAM_OK/US_BLIND` | камера отдаёт кадры; ультразвук залип на максимуме: не видит, но признака нет | да |
| `CAM_LOST/US_CLEAR` | камера пропала (обнаружено за 128 мс); ультразвук исправен, препятствий нет | да |
| `CAM_LOST/US_OBSTACLE` | камера пропала (обнаружено за 128 мс); ультразвук видит препятствие ближе d_stop | да |
| `CAM_LOST/US_LOST` | камера пропала (обнаружено за 128 мс); ультразвук пропал (обнаружено за 416 мс) | да |
| `CAM_LOST/US_BLIND` | камера пропала (обнаружено за 128 мс); ультразвук залип на максимуме: не видит, но признака нет | да |

| Из состояния | Событие | В состояние | Комментарий (физическая связь) |
|---|---|---|---|
| `CAM_OK/US_CLEAR` | `obstacle_appears` | `CAM_OK/US_OBSTACLE` |  |
| `CAM_OK/US_OBSTACLE` | `obstacle_cleared` | `CAM_OK/US_CLEAR` |  |
| `CAM_OK/US_CLEAR` | `us_lost` | `CAM_OK/US_LOST` |  |
| `CAM_OK/US_OBSTACLE` | `us_lost` | `CAM_OK/US_LOST` |  |
| `CAM_OK/US_LOST` | `us_restored` | `CAM_OK/US_CLEAR` |  |
| `CAM_OK/US_CLEAR` | `us_blind` | `CAM_OK/US_BLIND` | необнаружимый отказ |
| `CAM_OK/US_OBSTACLE` | `us_blind` | `CAM_OK/US_BLIND` | необнаружимый отказ |
| `CAM_LOST/US_CLEAR` | `obstacle_appears` | `CAM_LOST/US_OBSTACLE` |  |
| `CAM_LOST/US_OBSTACLE` | `obstacle_cleared` | `CAM_LOST/US_CLEAR` |  |
| `CAM_LOST/US_CLEAR` | `us_lost` | `CAM_LOST/US_LOST` |  |
| `CAM_LOST/US_OBSTACLE` | `us_lost` | `CAM_LOST/US_LOST` |  |
| `CAM_LOST/US_LOST` | `us_restored` | `CAM_LOST/US_CLEAR` |  |
| `CAM_LOST/US_CLEAR` | `us_blind` | `CAM_LOST/US_BLIND` | необнаружимый отказ |
| `CAM_LOST/US_OBSTACLE` | `us_blind` | `CAM_LOST/US_BLIND` | необнаружимый отказ |
| `CAM_OK/US_CLEAR` | `cam_lost` | `CAM_LOST/US_CLEAR` |  |
| `CAM_LOST/US_CLEAR` | `cam_restored` | `CAM_OK/US_CLEAR` |  |
| `CAM_OK/US_OBSTACLE` | `cam_lost` | `CAM_LOST/US_OBSTACLE` |  |
| `CAM_LOST/US_OBSTACLE` | `cam_restored` | `CAM_OK/US_OBSTACLE` |  |
| `CAM_OK/US_LOST` | `cam_lost` | `CAM_LOST/US_LOST` |  |
| `CAM_LOST/US_LOST` | `cam_restored` | `CAM_OK/US_LOST` |  |
| `CAM_OK/US_BLIND` | `cam_lost` | `CAM_LOST/US_BLIND` |  |
| `CAM_LOST/US_BLIND` | `cam_restored` | `CAM_OK/US_BLIND` |  |
| `CAM_OK/US_BLIND`, `CAM_LOST/US_BLIND` | `collision` | то же (петля) | платформа сталкивается только когда ультразвук слеп незаметно (2.6: при обнаруженном отказе путь вслепую 0,136 м меньше запаса) |

**Автомат «Изделие»** (`I`), начальное состояние `ON_SHELF`

| Состояние | Расшифровка | Маркировано |
|---|---|---|
| `ON_SHELF` | стоит на столике стеллажа | да |
| `HELD` | в пальцах | да |
| `ON_TABLE` | стоит на столе зоны разгрузки в области 2.1 | да |
| `ON_TABLE_BAD` | на столе, но вне области или лежит | да |
| `DROPPED` | упало вне стола (пол) | да |

| Из состояния | Событие | В состояние | Комментарий (физическая связь) |
|---|---|---|---|
| `ON_SHELF` | `grasp_ok` | `HELD` |  |
| `HELD` | `placed` | `ON_TABLE` |  |
| `HELD` | `placed_bad` | `ON_TABLE_BAD` |  |
| `ON_TABLE_BAD` | `regrasp_ok` | `HELD` | повторный захват для перестановки |
| `ON_TABLE_BAD` | `item_fell` | `DROPPED` |  |
| `HELD` | `dropped_on_release` | `DROPPED` |  |
| `HELD` | `item_lost` | `DROPPED` |  |
| `ON_TABLE` | `item_fell` | `DROPPED` | изделие упало со стола или опрокинулось |
| `ON_TABLE` | `mission_done` | то же (петля) | успех можно записать, только если изделие на столе (R5) |

**Автомат «Право на движение»** (`R`), начальное состояние `FREE`

| Состояние | Расшифровка | Маркировано |
|---|---|---|
| `FREE` | ни платформа, ни рука не движутся | да |
| `BUSY_P` | движется платформа | нет |
| `BUSY_A` | движется рука | нет |

| Из состояния | Событие | В состояние | Комментарий (физическая связь) |
|---|---|---|---|
| `FREE` | `c_go_pick` | `BUSY_P` |  |
| `FREE` | `c_go_unload` | `BUSY_P` |  |
| `BUSY_P` | `at_pick` | `FREE` |  |
| `BUSY_P` | `at_unload` | `FREE` |  |
| `BUSY_P` | `c_stop` | `FREE` |  |
| `BUSY_P` | `collision` | `FREE` |  |
| `FREE` | `c_arm_to_pre` | `BUSY_A` |  |
| `FREE` | `c_arm_approach` | `BUSY_A` |  |
| `FREE` | `c_arm_carry` | `BUSY_A` |  |
| `FREE` | `c_arm_to_place` | `BUSY_A` |  |
| `BUSY_A` | `pre_done` | `FREE` |  |
| `BUSY_A` | `appr_done` | `FREE` |  |
| `BUSY_A` | `carry_done` | `FREE` |  |
| `BUSY_A` | `place_done` | `FREE` |  |
| `BUSY_A` | `arm_fault` | `FREE` |  |
| `BUSY_P` | `estop_lost` | `FREE` |  |
| `BUSY_A` | `estop_lost` | `FREE` |  |
| `FREE` | `estop_lost` | то же (петля) |  |
