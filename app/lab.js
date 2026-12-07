const $ = id => document.getElementById(id);
const choices = [...document.querySelectorAll('[data-task]')];
const sources = { 'c-example': '/examples/integrate.c', 'cpp-example': '/examples/integrate.cpp' };

for (const button of choices) {
  button.onclick = async () => {
    const task = button.dataset.task;
    const status = $('lab-status');
    const output = $('lab-output');
    const source = $('lab-source');
    for (const choice of choices) {
      choice.disabled = true;
      choice.setAttribute('aria-pressed', String(choice === button));
    }
    status.textContent = '运行中';
    output.textContent = task === 'full' ? '正在执行完整大图基准，请稍候。' : '正在运行 C / C++ 原生程序。';
    source.hidden = true;
    source.open = false;
    try {
      const response = await fetch('/api/lab', { method: 'POST', headers: { 'X-PathLab': '1' }, body: task });
      output.textContent = await response.text();
      status.textContent = response.ok ? '运行通过' : '运行失败';
      if (sources[task] && response.ok) {
        const code = await fetch(sources[task]);
        if (code.ok) {
          $('lab-code').textContent = await code.text();
          source.hidden = false;
        }
      }
    } catch {
      status.textContent = '连接失败';
      output.textContent = '无法连接原生服务。';
    } finally {
      for (const choice of choices) choice.disabled = false;
    }
  };
}

fetch('/api/session')
  .then(response => response.ok ? response.json() : null)
  .then(session => {
    if (session?.desktop) $('exit-app').hidden = false;
    if (!session?.version) return;
    $('app-version').textContent = session.version;
    if (/^[0-9a-f]{7,64}$/i.test(session.commit)) {
      const link = $('app-commit');
      link.textContent = session.commit.slice(0, 7);
      link.href = 'https://github.com/liulikui/PathLab/commit/' + session.commit;
      link.title = '在 GitHub 查看此提交';
      link.hidden = false;
    }
  })
  .catch(() => {});

$('exit-app').onclick = async () => {
  try {
    const response = await fetch('/api/exit', { method: 'POST', headers: { 'X-PathLab': '1' }, body: '' });
    if (!response.ok) throw new Error();
    document.querySelector('.modes').hidden = true;
    document.querySelector('.engine').hidden = true;
    $('exit-app').hidden = true;
    for (const choice of choices) choice.disabled = true;
    $('lab-status').textContent = '已退出';
    $('lab-output').textContent = 'PathLab 已退出，可以关闭此页面。';
  } catch {
    $('lab-status').textContent = '退出失败';
  }
};
