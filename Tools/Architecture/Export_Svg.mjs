// 使用 Archify 自带的浏览器导出，保留字体、深浅主题及原始拓扑。
// 导出后自动将 CSS 变量（var(--...)）展开为固定色值，兼容 resvg 等非浏览器内核渲染器。
import fs from 'node:fs/promises';
import path from 'node:path';
import { pathToFileURL } from 'node:url';

function extractCssVars(block, target) {
  const declRe = /(--[a-zA-Z0-9_-]+)\s*:\s*([^;{}]+?)\s*(?:;|$)/g;
  let match;
  while ((match = declRe.exec(block)) !== null) {
    target.set(match[1], match[2].trim());
  }
}

function escapeRegExp(text) {
  return text.replace(/[.*+?^${}()|[\]\\]/g, '\\$&');
}

function collectSelectorVars(styleText, selector, target) {
  const re = new RegExp(`(?:^|\\n)\\s*${escapeRegExp(selector)}\\s*\\{([^}]*)\\}`, 'g');
  let match;
  while ((match = re.exec(styleText)) !== null) {
    extractCssVars(match[1], target);
  }
}

export function flattenSvgCssVariables(svgText, theme = 'dark') {
  const styleMatch = svgText.match(/<style[^>]*>([\s\S]*?)<\/style>/);
  if (!styleMatch) {
    return svgText;
  }

  const styleText = styleMatch[1];
  const presetMatch = svgText.match(/<svg[^>]*\bdata-preset="([^"]+)"/);
  const preset = presetMatch ? presetMatch[1] : 'classic';
  const resolvedTheme = theme === 'light' ? 'light' : 'dark';

  const vars = new Map();
  // 按 Archify 样式层叠顺序解析目标主题变量
  collectSelectorVars(styleText, ':root, [data-theme="dark"]', vars);
  collectSelectorVars(styleText, ':root, svg', vars);
  if (resolvedTheme === 'light') {
    collectSelectorVars(styleText, '[data-theme="light"]', vars);
    collectSelectorVars(styleText, 'svg[data-theme="light"]', vars);
  } else {
    collectSelectorVars(styleText, 'svg[data-theme="dark"]', vars);
  }
  if (preset && preset !== 'classic') {
    collectSelectorVars(styleText, `[data-preset="${preset}"][data-theme="${resolvedTheme}"]`, vars);
  }

  if (vars.size === 0) {
    return svgText;
  }

  // 递归展开 var(--name) 与 var(--name, fallback)，避免嵌套变量残留
  let flattened = svgText;
  for (let pass = 0; pass < 4; pass++) {
    let changed = false;
    flattened = flattened.replace(
      /var\(\s*(--[a-zA-Z0-9_-]+)\s*(?:,\s*([^)]+?)\s*)?\)/g,
      (full, name, fallback) => {
        if (vars.has(name)) {
          changed = true;
          return vars.get(name);
        }
        if (fallback !== undefined) {
          changed = true;
          return fallback.trim();
        }
        return full;
      }
    );
    if (!changed) break;
  }

  return flattened;
}

const rawArgs = process.argv.slice(2);
let theme = 'dark';
let flattenOnly = false;
const positional = [];
for (const arg of rawArgs) {
  if (arg === '--flatten') {
    flattenOnly = true;
  } else if (arg.startsWith('--theme=')) {
    theme = arg.slice('--theme='.length).trim();
  } else {
    positional.push(arg);
  }
}

if (theme !== 'dark' && theme !== 'light') {
  throw new Error(`不支持的主题: ${theme}（仅支持 dark 或 light）`);
}

if (flattenOnly) {
  const [inputSvg, outputSvg = inputSvg] = positional;
  if (!inputSvg) {
    throw new Error('用法: node Export_Svg.mjs --flatten <输入SVG> [输出SVG] [--theme=dark|light]');
  }
  const source = await fs.readFile(path.resolve(inputSvg), 'utf8');
  const flattened = flattenSvgCssVariables(source, theme).replace(/[ \t]+$/gm, '');
  await fs.writeFile(path.resolve(outputSvg), flattened, 'utf8');
  console.log(`SVG 变量已展开 (${theme}): ${path.resolve(outputSvg)}`);
  process.exit(0);
}

const [archifyRoot, input, output] = positional;
if (!archifyRoot || !input || !output) {
  throw new Error('用法: node Export_Svg.mjs <Archify目录> <输入HTML> <输出SVG> [--theme=dark|light]');
}

const { ChromeVisualBrowser, findChrome } = await import(
  pathToFileURL(path.resolve(archifyRoot, 'bin/visual-check.mjs')).href
);
const chrome = findChrome();
if (!chrome) throw new Error('导出 SVG 需要 Chrome / Chromium，可通过 ARCHIFY_CHROME 指定。');

const browser = new ChromeVisualBrowser(chrome);
try {
  const session = await browser.sessionPromise;
  const send = (method, params = {}) => browser.cdp.send(method, params, session);
  const loaded = browser.cdp.waitFor('Page.loadEventFired', session);
  await send('Page.navigate', { url: pathToFileURL(path.resolve(input)).href });
  await loaded;

  const result = await send('Runtime.evaluate', {
    awaitPromise: true,
    returnByValue: true,
    expression: `(async () => {
      await document.fonts.ready;
      let exported;
      const createUrl = URL.createObjectURL;
      const click = HTMLAnchorElement.prototype.click;
      URL.createObjectURL = blob => {
        if (blob.type.startsWith('image/svg+xml')) exported = blob;
        return createUrl.call(URL, blob);
      };
      HTMLAnchorElement.prototype.click = function () {
        if (!this.download) click.call(this);
      };
      try {
        await Archify.exportMenu.run('svg');
        if (!exported) throw new Error('Archify 未生成 SVG');
        return await exported.text();
      } finally {
        URL.createObjectURL = createUrl;
        HTMLAnchorElement.prototype.click = click;
      }
    })()`
  });
  if (result.exceptionDetails) {
    throw new Error(result.exceptionDetails.exception?.description || 'SVG 导出失败');
  }
  const flattened = flattenSvgCssVariables(result.result.value, theme).replace(/[ \t]+$/gm, '');
  await fs.writeFile(path.resolve(output), flattened, 'utf8');
  console.log(`SVG 已导出 (${theme}): ${path.resolve(output)}`);
} finally {
  await browser.close();
}
