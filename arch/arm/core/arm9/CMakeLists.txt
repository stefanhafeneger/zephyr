# SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
# SPDX-License-Identifier: Apache-2.0

zephyr_library()

zephyr_library_sources(
  reset.S
  vector_table.S
  prep_c.c
  stacks.c
  exc.S
  fault.c
  isr_wrapper.S
  switch.S
  thread.c
  cpu_idle.c
  # Generic once the GIC is compiled out (ARM_CUSTOM_INTERRUPT_CONTROLLER).
  ../cortex_a_r/irq_manage.c
  )

zephyr_library_sources_ifdef(CONFIG_ARCH_CACHE cache.c)
# No thread ID register (ARMv6K+): __aeabi_read_tp reads z_arm_tls_ptr, as on Cortex-M.
zephyr_library_sources_ifdef(CONFIG_THREAD_LOCAL_STORAGE ../cortex_m/__aeabi_read_tp.S)
# z_arm_svc (switch.S) calls z_irq_do_offload() with no arguments, as on Cortex-A/R.
zephyr_library_sources_ifdef(CONFIG_IRQ_OFFLOAD ../cortex_a_r/irq_offload.c)
