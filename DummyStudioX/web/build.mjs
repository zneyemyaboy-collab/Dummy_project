import { build } from 'esbuild';
import { readFileSync, writeFileSync, copyFileSync, mkdirSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { dirname, resolve } from 'node:path';
process.chdir(dirname(fileURLToPath(import.meta.url)));
const out = resolve('../dummy_studio/static');
mkdirSync(out, { recursive:true });
const prod = process.env.STUDIO_DEV !== '1';
await import('./mobile-model.mjs');
await build({ entryPoints:['src/app.tsx','src/phone.tsx'], outdir:out, bundle:true, minify:prod, target:'es2021',
  format:'esm', legalComments:'none', logLevel:'info', external:['/display.woff2','/sc.woff2','/tinos-regular.woff2','/tinos-bold.woff2'],
  define:{'process.env.NODE_ENV': JSON.stringify('production') } });
for (const [input,output] of Object.entries({
  'src/index.html':'index.html','src/phone.html':'phone.html','src/logo.svg':'logo.svg','sc.woff2':'sc.woff2',
  'phone-sc.woff2':'phone-sc.woff2','phone-display.woff2':'phone-display.woff2',
  'node_modules/@fontsource-variable/manrope/files/manrope-latin-wght-normal.woff2':'display.woff2',
  'node_modules/@fontsource/tinos/files/tinos-latin-400-normal.woff2':'tinos-regular.woff2',
  'node_modules/@fontsource/tinos/files/tinos-latin-700-normal.woff2':'tinos-bold.woff2'
})) copyFileSync(input,resolve(out,output));
const packages=['react','react-dom','scheduler','three','lucide-react','qrcode.react','@fontsource/tinos','@fontsource/ibm-plex-mono','@fontsource-variable/manrope'];
writeFileSync(resolve(out,'licenses.txt'),packages.map(pkg=>pkg+'\n'+readFileSync('node_modules/'+pkg+'/LICENSE','utf8')).join('\n\n')+'\n\n'+readFileSync('sc-license.txt','utf8'));
