import gymnasium as gym

gym.register(
    id="Rsarm-Push-Box-IL",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={"env_cfg_entry_point": f"{__name__}.il_push_env_cfg:RsarmIlPushEnvCfg"},
)
