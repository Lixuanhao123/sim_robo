import { readFile, writeFile } from 'node:fs/promises';
import { fileURLToPath } from 'node:url';
import { build } from 'esbuild';

const root = new URL('./', import.meta.url);
const read = (file, encoding) => readFile(new URL(file, root), encoding);
const model = '/URDF/genkiarm.urdf';
const urdf = await read('public' + model, 'utf8');
const paths = new Set([model]);
for (const [, filename] of urdf.matchAll(/<mesh\s+filename="([^"]+)"/g)) {
  paths.add('/URDF/' + filename);
}
const assets = {};
for (const path of paths) {
  const mime = path === model ? 'application/xml' : 'application/octet-stream';
  assets[path] = `data:${mime};base64,${(await read('public' + path)).toString('base64')}`;
}
const entry = await read('index.js', 'utf8');
const manager = 'const manager = new LoadingManager();';
if (!entry.includes(manager)) throw new Error('找不到模型加载入口');
const { outputFiles } = await build({
  stdin: {
    contents: entry.replace(manager, manager +
      '\n    manager.setURLModifier(url => globalThis.offlineRobotAssets[url] ?? url);'),
    resolveDir: fileURLToPath(root),
    sourcefile: 'index.js',
  },
  bundle: true,
  format: 'iife',
  minify: true,
  write: false,
});
const script = ('globalThis.offlineRobotAssets=' + JSON.stringify(assets) + ';\n' +
  outputFiles[0].text).replace(/<\/script/gi, '<\\/script');
const template = await read('index.html', 'utf8');
const tag = '<script type="module" src="./index.js"></script>';
if (!template.includes(tag)) throw new Error('找不到网页脚本标签');
const icon = (await read('public/favicon.ico')).toString('base64');
const html = template
  .replace(tag, () => `<script>${script}</script>`)
  .replace(/<script[^>]+src="(?:https:\/\/buttons\.github\.io\/buttons\.js|\/_vercel\/insights\/script\.js)"[^>]*><\/script>/g, '')
  .replace('href="/favicon.ico"', `href="data:image/x-icon;base64,${icon}"`);
await writeFile(new URL('机械臂仿真环境.html', root), html, 'utf8');
