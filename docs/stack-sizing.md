# Stack sizing of the KNX tasks

Two tasks run KNX code:

| Task | Stack | Runs |
|---|---:|---|
| `knx_service` | 32,768 B (`kKnxServiceTaskStackSize`) | Start-up, the stack's `loop()`, group-write events, publication, persistence |
| `knx_tp1_rx` | 8,192 B (`CONFIG_KNX_RX_TASK_STACK_SIZE`, the maximum of its range) | Reception, the Data Secure transforms, management dispatch and the response. On KNXnet/IP it has the same name, waits in the routing socket and also unwraps Secure Routing |

## What the device reports

`main/src/knx_stack_watch.cpp` logs the free stack of both tasks at the end of
start-up, on every lifecycle change and every 10 minutes, with the worst value
since boot, and warns below 1 KB. The worst values are also the read-only
service-channel item `knx.stack` ("svc N rx N bytes free", -1 = not seen), which
the KNX IP image shows over BLE. The TP1 image has no service channel, so there
it is the log only.

Measured on the TP1 image, from start-up through secured group communication
after an ETS6 download with Data Secure: at least 24,096 B free in
`knx_service` and 7,164 B free in `knx_tp1_rx`. The KNX IP image has not been
measured.

## Static report

A measurement build adds `-fstack-usage -fcallgraph-info=su` to every object:

```bash
idf.py -B build_su -DHABINARI_STACK_USAGE=ON build   # plus the image's SDKCONFIG_DEFAULTS
tools/stack_report.py build_su knxServiceTask Tp1DataLinkLayer::rxTaskFunc \
    --edges tools/stack_report.edges
```

It prints the deepest resolved call chain, the largest frames and the indirect
calls where the chain stops. `tools/stack_report.edges` joins the receive path's
known indirect calls. The totals are lower bounds: what runs behind an
unresolved call is not in them. The deepest receive chain is a management
request answered under Data Secure.

## Sizing rule

Size = measured peak × 1.25 + 1 KB, rounded up to 512 B. Take the peak over:

1. a cold boot, uncommissioned, and a boot with Data Secure keys in force;
2. a full secure ETS download;
3. a property enumeration (device info in ETS);
4. a Master Reset from ETS;
5. a client reading every group object in one burst;
6. on KNX IP, a backbone key download and Secure Routing traffic;
7. a day of normal traffic.

If the receive task's peak exceeds 6.5 KB, raise the Kconfig range of
`KNX_RX_TASK_STACK_SIZE` and its default. The sizes above are larger than the
rule asks for on the figures measured so far; not every step has been measured.
