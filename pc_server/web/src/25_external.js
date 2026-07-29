/*
 * External policy / trajectory lease UI.
 */
const externalControl = {
  sessionId: null,
  enabled: false,
  polling: false
};

function setExternalPanelVisible(visible) {
  $('externalPanel').hidden = !visible;
  $('externalToggle').classList.toggle('selected', visible);
}

function renderExternalStatus(status) {
  externalControl.enabled = Boolean(status.enabled);
  $('externalState').textContent = status.enabled ? 'ENABLED' : 'DISABLED';
  $('externalState').className = status.enabled ? 'ok' : 'bad';
  $('externalModeState').textContent = status.mode || '—';
  $('externalHeartbeat').textContent = Number.isFinite(status.heartbeat_age_s)
    ? `${status.heartbeat_age_s.toFixed(2)} s`
    : '—';
  $('externalLast').textContent = status.last_error || status.last_command || '—';
  // Before a session is enabled the checkbox is a local configuration for
  // the next enable request. Do not overwrite that choice with the inactive
  // manager's previous/default value on every status poll.
  if (status.enabled) {
    $('externalCollision').checked = Boolean(status.self_collision);
  }
  $('externalEnable').textContent = status.enabled
    ? 'DISABLE EXTERNAL CONTROL'
    : 'ENABLE EXTERNAL CONTROL';
  $('externalMode').disabled = status.enabled;
  $('externalCollision').disabled = status.enabled && !externalControl.sessionId;
}

async function externalRequest(operation, body = {}) {
  const response = await fetch(`/api/external-control/${operation}`, {
    method: 'POST',
    headers: {'Content-Type': 'application/json'},
    body: JSON.stringify(body),
    cache: 'no-store'
  });
  const reply = await response.json();
  if (!reply.ok) throw new Error(reply.error || 'external control error');
  renderExternalStatus(reply);
  return reply;
}

async function refreshExternalStatus() {
  if (externalControl.polling) return;
  externalControl.polling = true;
  try {
    if (externalControl.sessionId) {
      await externalRequest('heartbeat', {
        session_id: externalControl.sessionId
      });
      return;
    }
    const response = await fetch('/api/external-control/status', {cache:'no-store'});
    renderExternalStatus(await response.json());
  } catch (error) {
    if (externalControl.sessionId) {
      externalControl.sessionId = null;
    }
    $('externalLast').textContent = String(error);
  } finally {
    externalControl.polling = false;
  }
}

function installExternalControl() {
  $('externalExample').textContent =
`from external_control_client import WalkingArms

with WalkingArms("http://SERVER:8080") as robot:
    robot.step(
        arms={"left_elbow": 1.0},
        velocity={"x": 0.2, "y": 0, "yaw": 0},
    )`;

  $('externalToggle').addEventListener('click', () => {
    const show = $('externalPanel').hidden;
    setExternalPanelVisible(show);
    if (show) {
      setControlPanelVisible(false);
      setArmPanelVisible(false);
    }
  });
  $('externalClose').addEventListener('click', () => setExternalPanelVisible(false));
  $('externalEnable').addEventListener('click', async () => {
    try {
      if (externalControl.enabled) {
        if (!externalControl.sessionId) {
          throw new Error('Session vlastní jiný klient; použij jeho token nebo nouzový STOP');
        }
        await externalRequest('disable', {session_id: externalControl.sessionId});
        externalControl.sessionId = null;
      } else {
        const reply = await externalRequest('enable', {
          mode: $('externalMode').value,
          self_collision: $('externalCollision').checked
        });
        externalControl.sessionId = reply.session_id;
      }
    } catch (error) {
      $('externalLast').textContent = String(error);
    }
  });
  $('externalCollision').addEventListener('change', async () => {
    if (!externalControl.sessionId) return;
    try {
      await externalRequest('configure', {
        session_id: externalControl.sessionId,
        self_collision: $('externalCollision').checked
      });
    } catch (error) {
      $('externalLast').textContent = String(error);
    }
  });
  refreshExternalStatus();
  // Background tabs may throttle timers to roughly one tick per second.
  // This remains comfortably below the server's 3 s lease timeout.
  setInterval(refreshExternalStatus, 500);
}
