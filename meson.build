project('tcu_muxer', 'c', version: '0.1', meson_version: '>=1.6.0')

# gcc's static analyzer follows every error path, so a malloc or FILE
# stream that is not released fails the build. Other reports are only
# warnings for now.
fanalyzer_cc = meson.get_compiler('c')
if fanalyzer_cc.get_id() == 'gcc' and fanalyzer_cc.has_argument('-fanalyzer')
    add_project_arguments(
        '-fanalyzer',
        fanalyzer_cc.get_supported_arguments(
            '-Wno-error=analyzer-possible-null-dereference',
            '-Wno-error=analyzer-null-dereference',
            '-Wno-error=analyzer-out-of-bounds',
            '-Wno-error=analyzer-deref-before-check',
            '-Wno-error=analyzer-fd-leak',
            '-Wno-error=analyzer-infinite-loop',
            '-Wno-error=analyzer-shift-count-overflow',
            '-Wno-error=analyzer-shift-count-negative',
            '-Wno-error=analyzer-allocation-size',
            '-Wno-error=analyzer-null-argument',
            '-Wno-error=analyzer-possible-null-argument',
        ),
        language: 'c',
    )
endif

thread_dep = dependency('threads')

if get_option('tx_passthrough')
    add_project_arguments('-DTX_PASSTHROUGH=1', language: 'c')
endif

executable(
    'tcu_muxer',
    ['tcu_com.c', 'raw_capture.c', 'rx_stall.c'],
    dependencies: thread_dep,
)

if get_option('tests').allowed()
    pty_test = executable(
        'tcu_muxer_pty_test',
        ['tests/test_pty_output.c', 'raw_capture.c', 'rx_stall.c'],
        dependencies: thread_dep,
    )
    test('pty-output-retry-and-reconnect', pty_test, timeout: 20)
    python = find_program('python3')
    hup_test_muxer = executable(
        'tcu_muxer_hup_test',
        ['tcu_com.c', 'raw_capture.c', 'rx_stall.c'],
        c_args: '-DUUCP_DIR="/tmp"',
        dependencies: thread_dep,
    )
    test(
        'tx-passthrough',
        python,
        args: [
            files('tests/test_tx_passthrough.py'),
            hup_test_muxer,
        ] + (get_option('tx_passthrough') ? ['--passthrough'] : []),
        timeout: 30,
    )
    test(
        'physical-uart-hup-reopen',
        python,
        args: [files('tests/test_physical_uart_hup.py'), hup_test_muxer],
        timeout: 60,
    )
    rx_stall_test = executable(
        'tcu_muxer_rx_stall_test',
        'tests/test_rx_stall.c',
    )
    test('rx-stall-detection-and-backoff', rx_stall_test)
    stall_fixture = executable(
        'tcu_muxer_stall_fixture',
        ['tcu_com.c', 'raw_capture.c', 'rx_stall.c', 'tests/rx_stall_fixture.c'],
        c_args: '-DUUCP_DIR="/tmp"',
        link_args: '-Wl,--wrap=rx_stall_check',
        dependencies: thread_dep,
    )
    test(
        'silent-rx-stall-reopen',
        python,
        args: [files('tests/test_silent_rx_stall.py'), stall_fixture],
        timeout: 20,
    )
endif
