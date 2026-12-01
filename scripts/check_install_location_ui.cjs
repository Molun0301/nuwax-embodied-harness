/* 从共享安装向导的公开挂载入口验证设备路径预览、保存和下一步。 */
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const { setTimeout: delay } = require('node:timers/promises');

class Element {
  constructor(tag, attributes = {}, children = []) {
    this.tag = tag;
    this.attributes = attributes;
    this.children = children.flat().filter(value => value != null && value !== false);
    this.disabled = Boolean(attributes.disabled);
    this.value = attributes.value || '';
    this.listeners = new Map();
  }

  replaceChildren(...children) { this.children = children; }
  addEventListener(event, callback) { this.listeners.set(event, callback); }
  contains() { return false; }

  get text() {
    return this.children.map(child => child instanceof Element ? child.text : child).join('');
  }

  find(predicate) {
    if (predicate(this)) return this;
    for (const child of this.children) {
      if (child instanceof Element) {
        const found = child.find(predicate);
        if (found) return found;
      }
    }
  }

  click() {
    assert.equal(this.disabled, false, this.text);
    return (this.attributes.onclick || this.listeners.get('click'))();
  }
}

const dataModule = source => 'data:text/javascript,' + encodeURIComponent(source);
globalThis.makeElement = (tag, attributes, ...children) => new Element(tag, attributes, children);
globalThis.document = { activeElement: null };
let directoryDialog;
globalThis.confirmFolder = options => new Promise(resolve => { directoryDialog = { ...options, resolve }; });

const ui = dataModule(`
  export const h = globalThis.makeElement;
  export const confirmDialog = globalThis.confirmFolder;
  export const icon = () => '';
  export const toast = () => {};
  export const block = () => {};
  export const sub = () => {};
  export const copyText = () => {};
  export const enter = () => {};
  export const leave = () => {};
  export const slideHeight = () => {};
  export const progressBar = () => {};
`);
const modulePath = path.join(__dirname, '..', 'web/shared/system-pages.js');
const source = fs.readFileSync(modulePath, 'utf8').replace("'./neh-ui.js'", JSON.stringify(ui));
const installation = { location_editable: true, parent_dir: '/home/robot', install_dir: '/home/robot/Nuwax-embodied-harness' };
const requests = [];
const previews = new Map();
const directoryReads = new Map();
const response = value => ({ ok: true, json: async () => value });
const rejected = message => ({ ok: false, status: 400, json: async () => ({ error: { message } }) });

globalThis.fetch = async (url, options) => {
  const route = new URL(url, 'http://device.local');
  const parent = route.searchParams.get('parent_dir');
  const directory = route.searchParams.get('path');
  const api = route.pathname.replace('/api/manager/', '');
  requests.push({ api, options });
  if (api === 'status') return response({ installation: { ...installation } });
  if (api === 'hardware') return response({ hardware: { free_disk_bytes: 1234 } });
  if (api === 'modules') return response({ modules: [] });
  if (api === 'session') return response({ csrf_token: 'fixture-csrf' });
  if (api === 'install-location' && parent !== null) {
    return new Promise(resolve => previews.set(parent, resolve));
  }
  if (api === 'install-location' && options.method === 'PUT') {
    installation.parent_dir = JSON.parse(options.body).parent_dir;
    installation.install_dir = '/canonical/final';
    return response({ ...installation });
  }
  if (api === 'install-directories') {
    return new Promise(resolve => directoryReads.set(directory, resolve));
  }
  assert.fail('意外的管理请求 ' + url);
};

const root = new Element('main');
const button = text => root.find(node => node.tag === 'button' && node.text === text);
const field = () => root.find(node => node.attributes['aria-label'] === '安装位置');
const flush = () => new Promise(resolve => setImmediate(resolve));
function typePath(value) {
  const input = field();
  input.value = value;
  input.listeners.get('input')();
}

async function check() {
  const { mountWizard } = await import(dataModule(source));
  const wizard = mountWizard(root);
  await flush();
  assert.equal(field().value, installation.parent_dir);
  assert.equal(button('下一步').disabled, false);

  typePath('/older');
  assert.equal(button('下一步').disabled, true, '修改路径后立即停止使用旧安装位置');
  assert.equal(button('保存安装位置').disabled, true);
  await delay(320);
  typePath('/newer');
  await delay(320);
  previews.get('/newer')(response({ install_dir: '/canonical/newer' }));
  await flush();
  previews.get('/older')(response({ install_dir: '/canonical/older' }));
  await flush();
  assert.match(root.text, /\/canonical\/newer/);
  assert.doesNotMatch(root.text, /\/canonical\/older/);

  typePath('/failed');
  await delay(320);
  previews.get('/failed')(rejected('无法解析设备路径'));
  await flush();
  assert.match(root.text, /无法解析设备路径/);
  assert.equal(button('下一步').disabled, true);
  assert.equal(button('保存安装位置').disabled, true);
  button('放弃修改').click();
  assert.equal(button('下一步').disabled, false);

  const browse = button('浏览设备目录').click();
  const typed = directoryDialog.extra.find(node => node.attributes['aria-label'] === '设备目录路径');
  for (const directory of ['/older-dir', '/newer-dir']) {
    typed.value = directory;
    typed.listeners.get('keydown')({ key: 'Enter', preventDefault() {} });
  }
  directoryReads.get('/newer-dir')(response({
    path: '/canonical-dir', selection_path: '/newer-dir', directories: [], install_dir: '/canonical/final',
  }));
  await flush();
  directoryReads.get('/older-dir')(response({
    path: '/outdated-dir', directories: [], install_dir: '/outdated/install',
  }));
  await flush();
  directoryDialog.resolve(true);
  await browse;
  assert.equal(field().value, '/newer-dir');
  assert.match(root.text, /\/canonical\/final/);
  assert.equal(button('下一步').disabled, true);

  const before = requests.length;
  await button('保存安装位置').click();
  const save = requests.slice(before).find(row => row.api === 'install-location');
  assert.equal(save.options.headers['X-NEH-CSRF'], 'fixture-csrf');
  assert.deepEqual(JSON.parse(save.options.body), { parent_dir: '/newer-dir' });
  assert.ok(requests.slice(before).some(row => row.api === 'hardware'), '保存后重新核对所选磁盘');
  assert.equal(button('下一步').disabled, false);
  button('下一步').click();
  assert.match(root.text, /机器人类型/);
  wizard.destroy();
}

check().then(() => console.log('安装向导的路径预览、晚到响应、保存、磁盘复核和继续安装通过'))
  .catch(error => { console.error(error); process.exitCode = 1; });
