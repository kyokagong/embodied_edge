const assert = require('node:assert/strict');
const vm = require('node:vm');
const fs = require('node:fs');
class Element {
  constructor(tag) {this.tag=tag;this.children=[];this.textContent='';}
  append(...nodes) {this.children.push(...nodes);}
  replaceChildren(...nodes) {this.children=nodes;}
}
const window={};
vm.runInNewContext(fs.readFileSync(__dirname+'/../src/components/capabilities.js','utf8'),{window,document:{createElement:tag=>new Element(tag)}});
const root=new Element('div');
const text=el=>el.textContent+el.children.map(text).join('');
window.EdgeCapabilities.render(root,{capabilities:[{effective:false,reasons:['provider_not_implemented'],capability:{id:'teleop.full_body@1'}},{effective:true,reasons:[],capability:{id:'motion.named@1'}}]});
assert.match(text(root),/未实现/);
assert.match(text(root),/预制动作/);
assert.match(text(root),/可用/);
window.EdgeCapabilities.render(root,null);
assert.match(text(root),/暂无法读取/);
assert.doesNotMatch(text(root),/预制动作/,'failed refresh removes stale available catalog');
window.EdgeCapabilities.render(root,{capabilities:[{effective:false,reasons:['<script>'],capability:{id:'<img onerror=x>'}}]});
assert.match(text(root),/<img onerror=x>/,'untrusted provider text is displayed literally');
assert.equal(root.children[0].children[0].tag,'strong');
console.log('PASS: capabilities, missing provider, unavailable refresh, literal untrusted text');
