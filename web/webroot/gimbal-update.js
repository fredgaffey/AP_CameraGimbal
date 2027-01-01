(() => {
  const get = id => document.getElementById('update-' + id);
  let csrf = '', busy = false, sending = false;
  const show = s => {
    csrf = s.csrf;
    get('password').hidden = !s.default_password;
    if (!s.camera_running) { get('message').textContent = 'The camera application does not answer.'; return; }
    busy = s.phase !== 'idle';
    get('gimbal').textContent = s.gimbal_answers ? `${s.gimbal_version} (${s.gimbal_build})${s.gimbal_trial ? ', on trial' : ''}` : 'does not answer updates';
    get('camera').textContent = s.camera_version;
    get('previous').textContent = s.previous_build || 'none kept';
    get('vehicle').textContent = s.vehicle + (s.motors_on ? ', gimbal motors on' : '');
    get('count').textContent = s.updates;
    get('send').disabled = sending || busy;
    get('back').disabled = sending || busy || !s.previous_build;
    if (sending) return;
    get('progress').hidden = !busy;
    get('progress').value = s.percent;
    get('message').textContent = busy ? {checking: 'Checking', sending: 'Sending to the gimbal', trial: 'The gimbal is testing the new image', camera: 'Restarting for the camera half', restoring: 'Going back'}[s.phase] + '. Keep the power on.' : s.message;
  };
  const poll = async () => {
    try {
      const reply = await fetch('/gimbal/update.json', {cache: 'no-store'});
      if (reply.status === 401) { location.replace('/login'); return; }
      show(await reply.json());
    } catch (_) {
      if (!sending) get('message').textContent = 'No connection to the camera. An accepted update goes on without it.';
    }
    setTimeout(poll, 1000);
  };
  const answered = request => {
    sending = false;
    let reply = {};
    try { reply = JSON.parse(request.responseText); } catch (_) {}
    if (!reply.ok) alert(reply.message || 'The camera gave no answer.');
  };
  get('send').addEventListener('click', () => {
    const file = get('file').files[0];
    if (!file) { get('message').textContent = 'Choose a file first.'; return; }
    if (!confirm(`Install ${file.name}?`)) return;
    const request = new XMLHttpRequest();
    request.open('POST', '/gimbal/update');
    request.setRequestHeader('Content-Type', 'application/octet-stream');
    request.setRequestHeader('X-CSRF-Token', csrf);
    if (get('unknown').checked) request.setRequestHeader('X-Vehicle-Unknown', 'accept');
    request.upload.onprogress = event => {
      get('progress').hidden = false;
      get('progress').value = event.loaded * 100 / event.total;
      get('message').textContent = 'Uploading';
    };
    request.onload = request.onerror = () => answered(request);
    sending = true;
    get('send').disabled = true;
    request.send(file);
  });
  get('back').addEventListener('click', () => {
    if (!confirm('Install the earlier gimbal firmware again?')) return;
    const request = new XMLHttpRequest();
    request.open('POST', '/gimbal/update/rollback');
    request.setRequestHeader('Content-Type', 'application/x-www-form-urlencoded');
    request.onload = request.onerror = () => answered(request);
    sending = true;
    request.send('csrf=' + encodeURIComponent(csrf) + (get('unknown').checked ? '&vehicle_unknown=accept' : ''));
  });
  poll();
})();
