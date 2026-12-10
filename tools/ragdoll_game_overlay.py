"""Apply exact Build 59 optional ragdoll hooks to a staged Kingpin 1.21 SDK directory."""

import argparse
from pathlib import Path
import re


OVERLAY_FILES = (
    'g_combat.c',
    'g_cast.c',
    'g_misc.c',
    'g_utils.c',
    'g_weapon.c',
    'm_bbox.c',
    'ai_bitch.c',
    'ai_bum_sit.c',
    'ai_punk.c',
    'ai_runt.c',
    'ai_shorty.c',
    'ai_thug.c',
    'ai_thug_sit.c',
    'ai_whore.c',
    'g_phys.c',
)

RAGDOLL_HOOK_FILES = (
    'g_combat.c',
    'g_cast.c',
    'g_misc.c',
    'g_utils.c',
    'g_weapon.c',
    'm_bbox.c',
    'g_phys.c',
)


def write_if_changed(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.is_file() and path.read_bytes() == data:
        return False
    path.write_bytes(data)
    return True


def replace_once(text, old, new):
    count = text.count(old)
    if count != 1:
        raise ValueError(f'SDK hook site count={count} (expected 1): {old[:80]!r}')
    return text.replace(old, new, 1)


def function_source(text, name):
    matches = list(re.finditer(
        r'^(?:static\s+)?(?:void|qboolean)\s+' + re.escape(name) + r'\s*\([^;{}]*\)\s*\{',
        text,
        re.M,
    ))
    if len(matches) != 1:
        raise ValueError(f'SDK function missing or ambiguous: {name}')
    match = matches[0]
    depth = 0
    tokens = re.compile(r'/\*.*?\*/|//[^\n]*|"(?:\\.|[^"\\])*"|\'(?:\\.|[^\'\\])*\'|[{}]', re.S)
    for token in tokens.finditer(text, match.end() - 1):
        val = token.group()
        if val == '{':
            depth += 1
        elif val == '}':
            depth -= 1
            if depth == 0:
                return text[match.start():token.end()]
    raise ValueError(f'Unclosed SDK function: {name}')


def overlay_file(data, name):
    text = data.decode('latin1')
    newline = '\r\n' if '\r\n' in text else '\n'
    text = text.replace('\r\n', '\n')
    low = name.lower()
    if low in RAGDOLL_HOOK_FILES:
        include = '#include "g_local.h"'
        text = replace_once(text, include, include + '\n#include "rd_game_sdk.h"')

    if low == 'g_combat.c':
        original = function_source(text, 'SpawnGibShotOff')
        if not original.endswith('}'):
            raise ValueError('SpawnGibShotOff anchor mismatch')
        modified = re.sub(
            r'(numgibs /= 2;)',
            r'\1\n\t\tnumgibs = rd_game_sdk_limb_gib_count(self, numgibs);',
            original,
        )
        if modified.count('rd_game_sdk_limb_gib_count(') != 4:
            raise ValueError('Expected 4 limb gib count sites in SpawnGibShotOff')
        modified = replace_once(
            modified,
            '\n\t\t\t\tnumgibs = GIBS_BODY;',
            '\n\t\t\t\tif (rd_game_sdk_prevent_full_gib(self)) return;\n\n\t\t\t\tnumgibs = GIBS_BODY;',
        )
        text = replace_once(text, original, modified[:-1] + '\n\trd_game_sdk_died(self,0);\n}')

        for fn_name in ('T_Damage', 'T_DamageMDX'):
            orig_dmg = function_source(text, fn_name)
            observed = replace_once(
                orig_dmg,
                '\n{',
                '\n{\n\tvec3_t rd_velocity_before;\n\trd_game_sdk_observe_damage(targ,inflictor,dir,point,damage,knockback,dflags,mod,NULL);',
            )
            site = '\tdmg = (float)(damage);' if fn_name == 'T_Damage' else '\tif (!targ->takedamage)'
            observed = replace_once(observed, site, '\tVectorCopy(targ->velocity,rd_velocity_before);\n' + site)
            text = replace_once(text, orig_dmg, observed)

        sig = 'void Killed (edict_t *targ, edict_t *inflictor, edict_t *attacker, int damage, vec3_t point, int mdx_part, int mdx_subobject)\n{'
        text = replace_once(text, sig, sig + '\n\tint rd_was_alive = targ->deadflag != DEAD_DEAD;')
        die_call = 'targ->die (targ, inflictor, attacker, damage, point, mdx_part, mdx_subobject);'
        if text.count(die_call) != 2:
            raise ValueError('Expected 2 die callback sites in Killed')
        text = text.replace(die_call, die_call + '\n\t\trd_game_sdk_died(targ,rd_was_alive);')

        for suffix in ('0, 0', 'mdx_part, mdx_subobject'):
            call = 'Killed (targ, inflictor, attacker, take, point, ' + suffix + ');'
            text = replace_once(
                text,
                call,
                '{\n\t\t\t\tint rd_was_alive = targ->deadflag != DEAD_DEAD;'
                '\n\t\t\t\trd_game_sdk_observe_damage(targ,inflictor,dir,point,damage,knockback,dflags,mod,rd_velocity_before);'
                '\n\t\t\t\t' + call +
                '\n\t\t\t\trd_game_sdk_partial_blast(targ,inflictor,take,dflags,mod,rd_was_alive);\n\t\t\t}',
            )

        can_damage = 'qboolean CanDamage (edict_t *targ, edict_t *inflictor)\n{'
        text = replace_once(
            text,
            can_damage,
            can_damage + '\n\tint rd_visible=rd_game_sdk_can_damage(targ,inflictor);\n\tif(rd_visible>=0)return rd_visible;',
        )

        for fn_name in ('T_RadiusDamage', 'T_RadiusDamage_Fire'):
            orig_rad = function_source(text, fn_name)
            center = '\t\tVectorAdd (ent->mins, ent->maxs, v);\n\t\tVectorMA (ent->s.origin, 0.5, v, v);'
            mod_rad = replace_once(
                orig_rad,
                center,
                '\t\tif (!rd_game_sdk_radius_point(ent,inflictor->s.origin,v)) {\n' + center + '\n\t\t}',
            )
            mod_rad = mod_rad.replace('ent->s.origin', 'rd_game_sdk_damage_origin(ent)')
            text = replace_once(text, orig_rad, mod_rad)

        gib_center = '\tVectorMA (gib->s.origin, (gib->mins[2] + gib->maxs[2]) * 0.5, up, gib->s.origin);'
        text = replace_once(text, gib_center, gib_center + '\n\trd_game_sdk_gib_origin(self,mdx_part,mdx_subobject,gib);')

    elif low == 'g_cast.c':
        orig = function_source(text, 'DeathByGib')
        mod = replace_once(orig, '\n{', '\n{\n\tif (rd_game_sdk_prevent_full_gib(self)) return false;')
        text = replace_once(text, orig, mod)

    elif low == 'g_misc.c':
        orig = function_source(text, 'GibEntity')
        mod = replace_once(orig, '\n{', '\n{\n\tint rd_visible;')
        mod = replace_once(mod, '\tint\t\tm, n;', '\tint\t\tm, n;\n\trd_visible=rd_game_sdk_relocate_full_gib(self);')
        mod = replace_once(
            mod,
            'if (inflictor->client || VectorCompare(',
            'if (rd_visible || inflictor->client || VectorCompare(',
        )
        text = replace_once(text, orig, mod)

    elif low == 'g_utils.c':
        text = replace_once(
            text,
            'e->active_node_data = level.node_data;',
            'e->active_node_data = level.node_data;\n\trd_game_sdk_spawn(e);',
        )
        text = replace_once(
            text,
            'ed->inuse = false;',
            'ed->inuse = false;\n\trd_game_sdk_freed(ed);',
        )
        dist = '\t\tfor (j=0 ; j<3 ; j++)\n\t\t\teorg[j] = org[j] - (from->s.origin[j] + (from->mins[j] + from->maxs[j])*0.5);'
        text = replace_once(
            text,
            dist,
            '\t\tif (rd_game_sdk_radius_point(from,org,eorg)) {\n'
            '\t\t\tfor(j=0;j<3;j++)eorg[j]=org[j]-eorg[j];\n\t\t} else {\n' + dist + '\n\t\t}',
        )

    elif low == 'g_weapon.c':
        orig = function_source(text, 'fire_lead')
        mod = replace_once(orig, '\n{', '\n{\n\tuint32_t rd_shot_mark = rd_game_sdk_begin_shot();\n\tint rd_shot_valid = 0;')
        spread = '\t\tVectorMA (end, u, up, end);'
        if mod.count(spread) < 1:
            raise ValueError('fire_lead spread anchor missing')
        mod = mod.replace(spread, spread + '\n\t\trd_shot_valid = 1;', 1)
        bubble = '\t// if went through water, determine where the end and make a bubble trail'
        mod = replace_once(
            mod,
            bubble,
            '\tif (rd_shot_valid) {\n'
            '\t\tif (water) {\n'
            '\t\t\trd_game_sdk_shot(self,start,water_start,kick,mod,rd_shot_mark);\n'
            '\t\t\trd_game_sdk_shot(self,water_start,end,kick,mod,rd_shot_mark);\n'
            '\t\t} else rd_game_sdk_shot(self,start,end,kick,mod,rd_shot_mark);\n'
            '\t}\n\n' + bubble,
        )
        text = replace_once(text, orig, mod)

    elif low == 'm_bbox.c':
        text = replace_once(
            text,
            '\tbbox_cnt = 0;',
            '\tif(rd_game_sdk_mdx(targ,point,end,&tr))return tr;\n\tbbox_cnt = 0;',
        )

    elif low in ('ai_bitch.c', 'ai_thug_sit.c'):
        site = '\tself->s.skinnum = (self->skin-1) * 3;'
        text = replace_once(
            text,
            site,
            '\tif (!self->art_skins) {\n'
            '\t\tself->art_skins = gi.TagMalloc(12, TAG_LEVEL);\n'
            '\t\tstrcpy(self->art_skins, "001 001 001");\n'
            '\t}\n\n' + site,
        )

    elif low in ('ai_bum_sit.c', 'ai_punk.c', 'ai_runt.c', 'ai_shorty.c', 'ai_thug.c', 'ai_whore.c'):
        text = replace_once(
            text,
            '\t\tself->art_skins = "001 001 001";',
            '\t\tself->art_skins = gi.TagMalloc(12, TAG_LEVEL);\n'
            '\t\tstrcpy(self->art_skins, "001 001 001");',
        )

    elif low == 'g_phys.c':
        pass
    else:
        raise ValueError(f'No ragdoll overlay rule for {name}')

    if low in ('g_weapon.c', 'g_combat.c', 'g_phys.c', 'm_bbox.c'):
        trace_fn = 'rd_game_sdk_projectile_trace (' if low == 'g_phys.c' else 'rd_game_sdk_trace ('
        text = re.sub(r'\bgi\.trace\s*\(', trace_fn, text)

    return text.replace('\n', newline).encode('latin1')


def main():
    parser = argparse.ArgumentParser(description='Stage clean Kingpin SDK + apply ragdoll overlay.')
    parser.add_argument('--src', required=True, help='Clean staged SDK directory (read-only)')
    parser.add_argument('--dst', required=True, help='Target ragdoll SDK directory')
    args = parser.parse_args()

    src_dir = Path(args.src)
    dst_dir = Path(args.dst)
    if not src_dir.is_dir():
        raise SystemExit(f'Missing clean SDK directory: {src_dir}')
    dst_dir.mkdir(parents=True, exist_ok=True)

    changed = 0
    overlaid = 0
    overlay_set = set(OVERLAY_FILES)
    for entry in sorted(src_dir.iterdir()):
        if not entry.is_file():
            continue
        low = entry.name.lower()
        raw = entry.read_bytes()
        if low in overlay_set:
            out_bytes = overlay_file(raw, entry.name)
            overlaid += 1
        else:
            out_bytes = raw
        if write_if_changed(dst_dir / low, out_bytes):
            changed += 1
    print(f'ragdoll_game_overlay: {overlaid} overlaid, {changed} updated in {dst_dir}')


if __name__ == '__main__':
    main()
