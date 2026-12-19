本版本基于 rmul2026_sp_adapt(4) 修改：

1) User/component/cmd.c
   - 修复 AUTOAIM 的 host_overwrite 被下一帧 else 自动清零的问题。
   - host_overwrite 现在根据 ai_status 持续锁存，直到 AI_STATUS_STOP。

2) User/component/cmd.c / CMD_ParseHost
   - AI 控制期间保持 SHOOT_MODE_LOADED。
   - cmd->shoot.fire = host->fire。
   - 不再因为视觉 fire=false 就切 SHOOT_MODE_SAFE，避免摩擦轮反复停启。

注意：修改后需要重新编译并下载 STM32 固件。不要执行 config init，不需要擦除校准参数。
