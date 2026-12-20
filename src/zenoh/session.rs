
use std::sync::Arc;

use anyhow::{Result};
use zenoh::Session;

/// Zenoh Session 管理器
///
/// 负责：
/// - 加载 Zenoh 配置
/// - 创建 Zenoh Session
/// - 管理 Session 生命周期
/// - 向其他模块提供共享 Session
///
/// 不负责任何业务 Publisher / Subscriber。
#[derive(Clone)]
pub struct ZenohSession {
    session: Arc<Session>,
}

impl ZenohSession {
    /// 创建 Zenoh Session
    ///
    /// config_path 为空时使用默认配置。
    /// 否则从指定文件加载配置。
    pub async fn new(config_path: &str) -> Result<Arc<Self>> {
        let config = if config_path.is_empty() {
            zenoh::Config::default()
        } else {
            zenoh::Config::from_file(config_path)
                .map_err(|e| anyhow::anyhow!("从文件加载 Zenoh 配置失败 ({config_path:?}): {e}"))?
        };

        let session = zenoh::open(config)
            .await
            .map_err(|e| anyhow::anyhow!("创建 Zenoh Session 失败: {e}"))?;

        log::info!("Zenoh Session 已创建");

        Ok(Arc::new(Self {
            session: Arc::new(session),
        }))
    }

    /// 获取 Session 的引用
    pub fn session(&self) -> &Arc<Session> {
        &self.session
    }

    /// 获取 Session 的 Arc 所有权
    ///
    /// 供 Transport 模块持有共享 Session。
    pub fn session_arc(&self) -> Arc<Session> {
        Arc::clone(&self.session)
    }
}
